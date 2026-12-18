#!/usr/bin/env python3
"""Drive the GBP simulator/visualiser production stack and preserve proof."""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import socket
import struct
import subprocess
import sys
import time
from typing import Any


REPO = Path(__file__).resolve().parents[4]


def resolve(path: str) -> Path:
    candidate = Path(path)
    return candidate.resolve() if candidate.is_absolute() else (REPO / candidate).resolve()


def write_json(path: Path, value: Any) -> None:
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n")


def read_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text())


def run_build(log_path: Path) -> str:
    with log_path.open("w") as log:
        process = subprocess.run(
            ["cargo", "build", "-p", "simulator", "-p", "visualiser"],
            cwd=REPO,
            stdout=log,
            stderr=subprocess.STDOUT,
            text=True,
        )
    return "ok" if process.returncode == 0 else f"failed({process.returncode})"


def make_verification_config(run_dir: Path) -> Path:
    source = (REPO / "config/config.toml").read_text()
    screenshot = str((run_dir / "visualiser.png").resolve())
    source, screenshot_count = re.subn(
        r"(\[addons\.screenshot\][\s\S]*?enabled\s*=\s*)false",
        r"\1true",
        source,
        count=1,
    )
    source, path_count = re.subn(
        r'(\[addons\.screenshot\][\s\S]*?output_path\s*=\s*)"[^\"]*"',
        lambda m: m.group(1) + json.dumps(screenshot),
        source,
        count=1,
    )
    source, monitor_count = re.subn(
        r"(\[addons\.debug_monitor\][\s\S]*?enabled\s*=\s*)false",
        r"\1true",
        source,
        count=1,
    )
    if (screenshot_count, path_count, monitor_count) != (1, 1, 1):
        raise RuntimeError("could not isolate all addon settings in config/config.toml")
    config = run_dir / "verification-config.toml"
    config.write_text(source)
    return config


class WsClient:
    def __init__(self, host: str, port: int, path: str = "/ws", timeout: float = 1.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(timeout)
        self.buffer = b""
        key = base64.b64encode(os.urandom(16)).decode("ascii")
        request = (
            f"GET {path} HTTP/1.1\r\n"
            f"Host: {host}:{port}\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            "Sec-WebSocket-Version: 13\r\n\r\n"
        )
        self.sock.sendall(request.encode("ascii"))
        response = b""
        while b"\r\n\r\n" not in response:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise RuntimeError("WebSocket handshake closed")
            response += chunk
        headers = response.split(b"\r\n\r\n", 1)
        if b" 101 " not in headers[0]:
            raise RuntimeError(f"WebSocket handshake failed: {headers[0]!r}")
        self.buffer = headers[1]
        expected = base64.b64encode(
            hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()
        )
        if expected not in headers[0]:
            raise RuntimeError("WebSocket accept header mismatch")

    def close(self) -> None:
        self.sock.close()

    def _take(self, count: int) -> bytes:
        while len(self.buffer) < count:
            self.buffer += self.sock.recv(max(4096, count - len(self.buffer)))
        result, self.buffer = self.buffer[:count], self.buffer[count:]
        return result

    def _frame(self) -> tuple[int, bytes]:
        first, second = struct.unpack("!BB", self._take(2))
        opcode = first & 0x0F
        length = second & 0x7F
        if length == 126:
            length = struct.unpack("!H", self._take(2))[0]
        elif length == 127:
            length = struct.unpack("!Q", self._take(8))[0]
        mask = self._take(4) if second & 0x80 else None
        payload = self._take(length)
        if mask:
            payload = bytes(value ^ mask[index % 4] for index, value in enumerate(payload))
        return opcode, payload

    def receive_text(self) -> str | None:
        while True:
            opcode, payload = self._frame()
            if opcode == 1:
                return payload.decode("utf-8")
            if opcode == 8:
                return None
            if opcode == 9:
                self.send(payload, opcode=10)
                continue

    def send(self, payload: bytes | str, opcode: int = 1) -> None:
        data = payload.encode("utf-8") if isinstance(payload, str) else payload
        mask = os.urandom(4)
        length = len(data)
        header = bytes([0x80 | opcode])
        if length < 126:
            header += bytes([0x80 | length])
        elif length <= 0xFFFF:
            header += bytes([0x80 | 126]) + struct.pack("!H", length)
        else:
            header += bytes([0x80 | 127]) + struct.pack("!Q", length)
        masked = bytes(value ^ mask[index % 4] for index, value in enumerate(data))
        self.sock.sendall(header + mask + masked)


def connect(port: int, timeout: float = 1.0) -> WsClient:
    return WsClient("127.0.0.1", port, timeout=timeout)


def receive_json(client: WsClient, deadline: float) -> dict[str, Any]:
    while time.monotonic() < deadline:
        try:
            text = client.receive_text()
            if text is None:
                raise RuntimeError("WebSocket closed before robot state arrived")
            value = json.loads(text)
            if isinstance(value, dict) and "robot_id" in value:
                return value
        except socket.timeout:
            continue
    raise TimeoutError("no RobotStateMsg arrived before deadline")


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


def wait_for_ready(
    run_dir: Path,
    port: int,
    timeout: float = 30.0,
    require_render: bool = True,
) -> dict[str, Any]:
    deadline = time.monotonic() + timeout
    samples: dict[int, dict[str, Any]] = {}
    last_error = ""
    while time.monotonic() < deadline:
        try:
            client = connect(port, timeout=0.75)
            try:
                sample_deadline = time.monotonic() + 1.5
                while len(samples) < 2 and time.monotonic() < sample_deadline:
                    sample = receive_json(client, min(sample_deadline, time.monotonic() + 0.75))
                    samples[sample["robot_id"]] = sample
            finally:
                client.close()
            screenshot = run_dir / "visualiser.png"
            rendered = screenshot.exists() and screenshot.stat().st_size > 0
            if sorted(samples) == [0, 1] and (rendered or not require_render):
                result = {"robots": samples}
                if rendered:
                    result["screenshot_bytes"] = screenshot.stat().st_size
                return result
        except (OSError, RuntimeError, TimeoutError) as error:
            last_error = str(error)
        time.sleep(0.2)
    raise TimeoutError(f"stack did not become usable: {last_error}; robots={sorted(samples)}")


def load_launch(run_dir: Path) -> dict[str, Any]:
    return read_json(run_dir / "launch.json")


def launch(args: argparse.Namespace) -> int:
    run_dir = resolve(args.run_dir)
    run_dir.mkdir(parents=True, exist_ok=True)
    for stale in ("simulator.pid", "visualiser.pid"):
        if (run_dir / stale).exists():
            raise RuntimeError(f"{run_dir / stale} exists; run cleanup before reusing this directory")

    build_log = run_dir / "build.log"
    build_result = run_build(build_log)
    if build_result != "ok":
        print(f"build failed; see {build_log}", file=sys.stderr)
        return 1

    config = make_verification_config(run_dir)
    sim_log = (run_dir / "simulator.log").open("w")
    display_available = bool(
        os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")
    )
    vis_log = (run_dir / "visualiser.log").open("w") if display_available else None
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
        stdout=sim_log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    (run_dir / "simulator.pid").write_text(str(simulator.pid))
    visualiser: subprocess.Popen[bytes] | None = None
    if display_available:
        env = os.environ.copy()
        env.update(
            {
                "WS_URL": f"ws://127.0.0.1:{args.port}/ws",
                "CONFIG_PATH": str(config),
                "MAP_PATH": str(REPO / "maps/test_loop_map.yaml"),
                "WGPU_ADAPTER_NAME": "llvmpipe",
                "RUST_LOG": "visualiser=info,bevy_render::renderer=info",
            }
        )
        visualiser = subprocess.Popen(
            [str(REPO / "target/debug/visualiser")],
            cwd=REPO,
            env=env,
            stdout=vis_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        (run_dir / "visualiser.pid").write_text(str(visualiser.pid))
    else:
        (run_dir / "visualiser.log").write_text(
            "visualiser not started: no display was provided; service-only verification\n"
        )
    revision = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=REPO, text=True
    ).strip()
    metadata = {
        "run_dir": str(run_dir),
        "scenario": str(resolve(args.scenario)),
        "port": args.port,
        "revision": revision,
        "simulator_pid": simulator.pid,
        "visualiser_pid": visualiser.pid if visualiser else None,
        "visualiser_started": bool(visualiser),
    }
    write_json(run_dir / "launch.json", metadata)
    try:
        ready = wait_for_ready(
            run_dir,
            args.port,
            require_render=bool(visualiser),
        )
    except Exception:
        sim_log.close()
        if vis_log:
            vis_log.close()
        print(f"launch did not become ready; run cleanup for {run_dir}", file=sys.stderr)
        raise
    sim_log.close()
    if vis_log:
        vis_log.close()
    print(json.dumps({"status": "ready", **ready}, sort_keys=True))
    return 0


def doctor(args: argparse.Namespace) -> int:
    run_dir = resolve(args.run_dir)
    launch_data = load_launch(run_dir)
    checks: dict[str, Any] = {}
    pids: dict[str, int] = {}
    expected_processes = [("simulator", "target/debug/simulator")]
    if launch_data.get("visualiser_started"):
        expected_processes.append(("visualiser", "target/debug/visualiser"))
    for name, expected in expected_processes:
        pid = int((run_dir / f"{name}.pid").read_text())
        command = process_command(pid)
        pids[name] = pid
        checks[f"{name}_process"] = {
            "pid": pid,
            "alive": process_alive(pid),
            "expected_command": expected,
            "command": command,
            "ok": process_alive(pid) and expected in command,
        }

    client = connect(launch_data["port"], timeout=1.0)
    try:
        samples: dict[int, dict[str, Any]] = {}
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and len(samples) < 2:
            sample = receive_json(client, min(deadline, time.monotonic() + 1.0))
            samples[sample["robot_id"]] = sample
    finally:
        client.close()
    screenshot = run_dir / "visualiser.png"
    sim_log = (run_dir / "simulator.log").read_text()
    vis_log = (run_dir / "visualiser.log").read_text()
    checks["websocket_robots"] = {
        "ids": sorted(samples),
        "sources": sorted({samples[robot_id]["source"] for robot_id in samples}),
        "ok": sorted(samples) == [0, 1]
        and all(samples[robot_id]["source"] == "Simulated" for robot_id in samples),
    }
    checks["simulator_listening"] = {
        "ok": "WebSocket server listening" in sim_log
    }
    if launch_data.get("visualiser_started"):
        checks["visualiser_connected"] = {
            "ok": "connected to simulator" in vis_log
        }
        checks["rendered_screenshot"] = {
            "path": str(screenshot),
            "bytes": screenshot.stat().st_size if screenshot.exists() else 0,
            "ok": screenshot.exists() and screenshot.stat().st_size > 0,
        }
    else:
        checks["visualiser"] = {
            "started": False,
            "ok": True,
            "stand_in": "service-only production WebSocket run",
        }
    ok = all(check.get("ok", False) for check in checks.values())
    result = {"ok": ok, "pids": pids, "checks": checks, "samples": samples}
    write_json(run_dir / "doctor.json", result)
    print(json.dumps(result, sort_keys=True))
    return 0 if ok else 1


def drive_pause_resume(args: argparse.Namespace) -> int:
    run_dir = resolve(args.run_dir)
    launch_data = load_launch(run_dir)
    client = connect(launch_data["port"], timeout=0.5)
    transcript: dict[str, Any] = {
        "actions": [
            '{"command":"pause"}',
            '{"command":"resume"}',
        ]
    }
    try:
        before: list[dict[str, Any]] = []
        deadline = time.monotonic() + 4.0
        while len(before) < 8 and time.monotonic() < deadline:
            sample = receive_json(client, min(deadline, time.monotonic() + 0.5))
            if len(before) == 0 or sample["position_s"] != before[-1]["position_s"]:
                before.append(sample)
        if len(before) < 2:
            raise RuntimeError("not enough moving telemetry before pause")
        transcript["before"] = before
        last_position = before[-1]["position_s"]

        client.send('{"command":"pause"}')
        time.sleep(0.20)
        quiet: list[dict[str, Any]] = []
        quiet_deadline = time.monotonic() + 0.70
        while time.monotonic() < quiet_deadline:
            try:
                text = client.receive_text()
                if text is not None:
                    quiet.append(json.loads(text))
            except socket.timeout:
                continue
        transcript["pause"] = {
            "quiet_window_seconds": 0.70,
            "messages_during_quiet_window": len(quiet),
        }
        if quiet:
            raise RuntimeError("RobotStateMsg still arrived during pause quiet window")

        client.send('{"command":"resume"}')
        resumed = None
        resume_deadline = time.monotonic() + 4.0
        while time.monotonic() < resume_deadline:
            sample = receive_json(client, min(resume_deadline, time.monotonic() + 0.5))
            if sample["robot_id"] == before[-1]["robot_id"] and sample["position_s"] > last_position + 0.01:
                resumed = sample
                break
        if resumed is None:
            raise RuntimeError("robot position did not advance after resume")
        transcript["resumed"] = resumed
        transcript["position_advance"] = resumed["position_s"] - last_position
        transcript["ok"] = True
    finally:
        client.close()
    write_json(run_dir / "drive-pause-resume.json", transcript)
    log = (run_dir / "simulator.log").read_text()
    if "simulation PAUSED" not in log or "simulation RESUMED" not in log:
        raise RuntimeError("pause/resume actions were not observed in simulator.log")
    print(json.dumps(transcript, sort_keys=True))
    return 0


def cleanup(args: argparse.Namespace) -> int:
    run_dir = resolve(args.run_dir)
    result: dict[str, Any] = {"run_dir": str(run_dir), "processes": {}}
    for name, expected in (("visualiser", "target/debug/visualiser"), ("simulator", "target/debug/simulator")):
        pid_file = run_dir / f"{name}.pid"
        entry: dict[str, Any] = {"pid_file": str(pid_file)}
        if pid_file.exists():
            pid = int(pid_file.read_text())
            command = process_command(pid)
            entry.update({"pid": pid, "command": command})
            owned = expected in command and os.getpgid(pid) == pid
            entry["owned"] = owned
            if owned and process_alive(pid):
                os.killpg(pid, signal.SIGTERM)
                deadline = time.monotonic() + 5.0
                while process_alive(pid) and time.monotonic() < deadline:
                    time.sleep(0.1)
                if process_alive(pid):
                    os.killpg(pid, signal.SIGKILL)
                entry["stopped"] = not process_alive(pid)
            else:
                entry["stopped"] = not process_alive(pid)
            pid_file.unlink()
        else:
            entry.update({"stopped": True, "skipped": True})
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
    launch_parser.set_defaults(handler=launch)
    doctor_parser = subcommands.add_parser("doctor")
    doctor_parser.add_argument("--run-dir", required=True)
    doctor_parser.set_defaults(handler=doctor)
    drive_parser = subcommands.add_parser("drive-pause-resume")
    drive_parser.add_argument("--run-dir", required=True)
    drive_parser.set_defaults(handler=drive_pause_resume)
    cleanup_parser = subcommands.add_parser("cleanup")
    cleanup_parser.add_argument("--run-dir", required=True)
    cleanup_parser.set_defaults(handler=cleanup)
    return command


if __name__ == "__main__":
    try:
        arguments = parser().parse_args()
        raise SystemExit(arguments.handler(arguments))
    except (OSError, RuntimeError, TimeoutError, ValueError) as error:
        print(f"verification error: {error}", file=sys.stderr)
        raise SystemExit(1)
