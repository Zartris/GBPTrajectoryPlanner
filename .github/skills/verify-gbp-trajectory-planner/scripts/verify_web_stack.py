#!/usr/bin/env python3
"""Launch and verify the simulator with the browser viewer."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
from typing import Any
from urllib.error import URLError
from urllib.request import urlopen


REPO = Path(__file__).resolve().parents[4]
WEB_VIEWER = REPO / "web-viewer"


def resolve(path: str) -> Path:
    candidate = Path(path)
    return candidate.resolve() if candidate.is_absolute() else (REPO / candidate).resolve()


def read_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text())


def write_json(path: Path, value: Any) -> None:
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n")


def process_alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False


def process_command(pid: int) -> str:
    path = Path(f"/proc/{pid}/cmdline")
    if not path.exists():
        return ""
    return path.read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()


def run_build(log_path: Path) -> None:
    commands = [
        (["cargo", "build", "-p", "simulator"], REPO),
        (["npm", "ci", "--no-audit", "--no-fund"], WEB_VIEWER),
        (["npm", "run", "build"], WEB_VIEWER),
    ]
    with log_path.open("w") as log:
        for command, cwd in commands:
            process = subprocess.run(
                command,
                cwd=cwd,
                stdout=log,
                stderr=subprocess.STDOUT,
                text=True,
            )
            if process.returncode != 0:
                raise RuntimeError(f"{' '.join(command)} exited {process.returncode}; see {log_path}")


def http_json(url: str, timeout: float = 1.0) -> dict[str, Any]:
    with urlopen(url, timeout=timeout) as response:
        value = json.load(response)
    if not isinstance(value, dict):
        raise RuntimeError(f"{url} did not return a JSON object")
    return value


def wait_for_ready(port: int, web_port: int, timeout: float = 30.0) -> dict[str, Any]:
    deadline = time.monotonic() + timeout
    last_error = ""
    while time.monotonic() < deadline:
        try:
            with urlopen(f"http://127.0.0.1:{web_port}/", timeout=0.75) as response:
                html = response.read().decode("utf-8")
            if 'id="root"' not in html:
                raise RuntimeError("viewer root is missing")
            status = http_json(f"http://127.0.0.1:{web_port}/api/status")
            viewer_map = http_json(f"http://127.0.0.1:{web_port}/api/map")
            if status.get("robot_count", 0) < 1:
                raise RuntimeError("scenario has no robots")
            if not viewer_map.get("nodes") or not viewer_map.get("edges"):
                raise RuntimeError("viewer map is empty")
            return {
                "viewer_url": f"http://127.0.0.1:{web_port}",
                "status": status,
                "map_nodes": len(viewer_map["nodes"]),
                "map_edges": len(viewer_map["edges"]),
            }
        except (OSError, URLError, RuntimeError, ValueError) as error:
            last_error = str(error)
            time.sleep(0.2)
    raise TimeoutError(f"viewer stack did not become ready: {last_error}")


def launch(args: argparse.Namespace) -> int:
    run_dir = resolve(args.run_dir)
    run_dir.mkdir(parents=True, exist_ok=True)
    for name in ("simulator.pid", "viewer.pid"):
        if (run_dir / name).exists():
            raise RuntimeError(f"{run_dir / name} exists; run cleanup before reuse")

    run_build(run_dir / "build.log")
    web_port = args.web_port or args.port + 1_000

    simulator_log = (run_dir / "simulator.log").open("w")
    simulator = subprocess.Popen(
        [
            str(REPO / "target/debug/simulator"),
            "--config",
            str(REPO / "config/config.toml"),
            "--scenario",
            str(resolve(args.scenario)),
            "--bind",
            f"127.0.0.1:{args.port}",
        ],
        cwd=REPO,
        stdout=simulator_log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    (run_dir / "simulator.pid").write_text(str(simulator.pid))

    viewer_log = (run_dir / "viewer.log").open("w")
    viewer_env = os.environ.copy()
    viewer_env["SIMULATOR_PORT"] = str(args.port)
    viewer = subprocess.Popen(
        [
            str(WEB_VIEWER / "node_modules/.bin/vite"),
            "preview",
            "--host",
            "127.0.0.1",
            "--port",
            str(web_port),
            "--strictPort",
        ],
        cwd=WEB_VIEWER,
        env=viewer_env,
        stdout=viewer_log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    (run_dir / "viewer.pid").write_text(str(viewer.pid))

    revision = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=REPO, text=True
    ).strip()
    metadata = {
        "run_dir": str(run_dir),
        "scenario": str(resolve(args.scenario)),
        "port": args.port,
        "web_port": web_port,
        "viewer_url": f"http://127.0.0.1:{web_port}",
        "revision": revision,
        "simulator_pid": simulator.pid,
        "viewer_pid": viewer.pid,
    }
    write_json(run_dir / "launch.json", metadata)
    try:
        ready = wait_for_ready(args.port, web_port)
    finally:
        simulator_log.close()
        viewer_log.close()
    write_json(run_dir / "ready.json", ready)
    print(json.dumps({"status": "ready", **ready}, sort_keys=True))
    return 0


def load_launch(run_dir: Path) -> dict[str, Any]:
    return read_json(run_dir / "launch.json")


def doctor(args: argparse.Namespace) -> int:
    run_dir = resolve(args.run_dir)
    launch_data = load_launch(run_dir)
    checks: dict[str, Any] = {}
    pids: dict[str, int] = {}
    expected = {
        "simulator": "target/debug/simulator",
        "viewer": "web-viewer/node_modules/.bin/vite preview",
    }
    for name, command_fragment in expected.items():
        pid = int((run_dir / f"{name}.pid").read_text())
        command = process_command(pid)
        alive = process_alive(pid)
        pids[name] = pid
        checks[f"{name}_process"] = {
            "pid": pid,
            "alive": alive,
            "command": command,
            "ok": alive and command_fragment in command,
        }

    checks["simulator_listening"] = {
        "ok": "WebSocket server listening" in (run_dir / "simulator.log").read_text()
    }
    status = http_json(f"{launch_data['viewer_url']}/api/status")
    viewer_map = http_json(f"{launch_data['viewer_url']}/api/map")
    checks["viewer_api"] = {
        "scenario": status.get("scenario"),
        "map_id": status.get("map_id"),
        "robot_count": status.get("robot_count"),
        "nodes": len(viewer_map.get("nodes", [])),
        "edges": len(viewer_map.get("edges", [])),
        "ok": status.get("robot_count") == 2
        and bool(viewer_map.get("nodes"))
        and bool(viewer_map.get("edges")),
    }
    ok = all(check.get("ok", False) for check in checks.values())
    result = {"ok": ok, "pids": pids, "checks": checks}
    write_json(run_dir / "doctor.json", result)
    print(json.dumps(result, sort_keys=True))
    return 0 if ok else 1


def browser_environment() -> dict[str, str]:
    env = os.environ.copy()
    env["GBP_REPO_ROOT"] = str(REPO)
    if env.get("PLAYWRIGHT_CHROMIUM_EXECUTABLE"):
        return env
    cache = Path.home() / ".cache/ms-playwright"
    candidates = sorted(cache.glob("chromium-*/chrome-linux64/chrome"))
    if candidates:
        env["PLAYWRIGHT_CHROMIUM_EXECUTABLE"] = str(candidates[-1])
    return env


def drive_features(args: argparse.Namespace) -> int:
    run_dir = resolve(args.run_dir)
    launch_data = load_launch(run_dir)
    node = shutil.which("node")
    if node is None:
        raise RuntimeError("node is required for browser verification")
    result = subprocess.run(
        [
            node,
            str(
                REPO
                / ".github/skills/verify-gbp-trajectory-planner/scripts/verify_all_features.mjs"
            ),
            "--url",
            launch_data["viewer_url"],
            "--output",
            str(run_dir),
        ],
        cwd=WEB_VIEWER,
        env=browser_environment(),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    (run_dir / "browser.log").write_text(result.stdout)
    if result.returncode != 0:
        raise RuntimeError(f"browser journey failed; see {run_dir / 'browser.log'}")
    journey = read_json(run_dir / "all-features.json")
    write_json(run_dir / "drive-pause-resume.json", journey)
    simulator_log = (run_dir / "simulator.log").read_text()
    if "simulation PAUSED" not in simulator_log or "simulation RESUMED" not in simulator_log:
        raise RuntimeError("pause and resume were not observed in simulator.log")
    print(json.dumps(journey, sort_keys=True))
    return 0


def cleanup(args: argparse.Namespace) -> int:
    run_dir = resolve(args.run_dir)
    result: dict[str, Any] = {"run_dir": str(run_dir), "processes": {}}
    expected = {
        "viewer": "web-viewer/node_modules/.bin/vite preview",
        "simulator": "target/debug/simulator",
    }
    for name, command_fragment in expected.items():
        pid_file = run_dir / f"{name}.pid"
        entry: dict[str, Any] = {"pid_file": str(pid_file)}
        if not pid_file.exists():
            entry.update({"stopped": True, "skipped": True})
            result["processes"][name] = entry
            continue
        pid = int(pid_file.read_text())
        command = process_command(pid)
        entry.update({"pid": pid, "command": command})
        owned = command_fragment in command and os.getpgid(pid) == pid
        entry["owned"] = owned
        if owned and process_alive(pid):
            os.killpg(pid, signal.SIGTERM)
            deadline = time.monotonic() + 5.0
            while process_alive(pid) and time.monotonic() < deadline:
                time.sleep(0.1)
            if process_alive(pid):
                os.killpg(pid, signal.SIGKILL)
        entry["stopped"] = not process_alive(pid)
        pid_file.unlink()
        result["processes"][name] = entry
    result["ok"] = all(item.get("stopped", False) for item in result["processes"].values())
    write_json(run_dir / "cleanup.json", result)
    print(json.dumps(result, sort_keys=True))
    return 0 if result["ok"] else 1


def parser() -> argparse.ArgumentParser:
    command = argparse.ArgumentParser(description=__doc__)
    subcommands = command.add_subparsers(dest="command", required=True)
    launch_parser = subcommands.add_parser("launch")
    launch_parser.add_argument("--run-dir", required=True)
    launch_parser.add_argument("--scenario", default="config/scenarios/merge.toml")
    launch_parser.add_argument("--port", type=int, default=3107)
    launch_parser.add_argument("--web-port", type=int)
    launch_parser.set_defaults(handler=launch)

    doctor_parser = subcommands.add_parser("doctor")
    doctor_parser.add_argument("--run-dir", required=True)
    doctor_parser.set_defaults(handler=doctor)

    drive_parser = subcommands.add_parser("drive-features")
    drive_parser.add_argument("--run-dir", required=True)
    drive_parser.set_defaults(handler=drive_features)

    compatibility_parser = subcommands.add_parser("drive-pause-resume")
    compatibility_parser.add_argument("--run-dir", required=True)
    compatibility_parser.set_defaults(handler=drive_features)

    cleanup_parser = subcommands.add_parser("cleanup")
    cleanup_parser.add_argument("--run-dir", required=True)
    cleanup_parser.set_defaults(handler=cleanup)
    return command


if __name__ == "__main__":
    try:
        arguments = parser().parse_args()
        raise SystemExit(arguments.handler(arguments))
    except (OSError, RuntimeError, TimeoutError, ValueError) as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
