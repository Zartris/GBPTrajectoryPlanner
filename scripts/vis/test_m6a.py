#!/usr/bin/env python3
"""Verify the browser viewer with the production simulator."""

import argparse
import shutil
import subprocess
import sys
from pathlib import Path


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--path", default="/tmp/viewer-test-screenshot.png")
    p.add_argument("--scenario", default="config/scenarios/merge.toml")
    p.add_argument("--port", type=int, default=3218)
    p.add_argument("--web-port", type=int, default=4218)
    p.add_argument("--timeout", type=float, default=180.0)
    return p.parse_args()


def main() -> int:
    args = parse_args()
    repo = Path(__file__).resolve().parent.parent.parent
    verifier = (
        repo
        / ".github/skills/verify-gbp-trajectory-planner/scripts/verify_web_stack.py"
    )
    run_dir = repo / "tmp/viewer-smoke"
    commands = [
        [
            sys.executable,
            str(verifier),
            "launch",
            "--run-dir",
            str(run_dir),
            "--scenario",
            args.scenario,
            "--port",
            str(args.port),
            "--web-port",
            str(args.web_port),
        ],
        [sys.executable, str(verifier), "doctor", "--run-dir", str(run_dir)],
        [sys.executable, str(verifier), "drive-pause-resume", "--run-dir", str(run_dir)],
    ]
    try:
        for command in commands:
            subprocess.run(command, cwd=repo, check=True, timeout=args.timeout)
        screenshot = run_dir / "viewer.png"
        output = Path(args.path)
        output.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(screenshot, output)
        print(f"[test_m6a] browser screenshot: {output}")
        return 0
    finally:
        subprocess.run(
            [sys.executable, str(verifier), "cleanup", "--run-dir", str(run_dir)],
            cwd=repo,
            check=False,
            timeout=10,
        )


if __name__ == "__main__":
    sys.exit(main())
