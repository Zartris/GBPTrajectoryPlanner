#!/bin/bash
# scripts/vis/screenshot.sh: capture the browser viewer after a real stack run.
#
# Usage:
#   scripts/vis/screenshot.sh [delay_secs] [output_path]
#
# Defaults:
#   delay_secs  = 2
#   output_path = /tmp/vis-screenshot.png
#
# The script launches the simulator and browser, drives the viewer, copies the
# browser screenshot, and cleans up both owned process groups.
#
# Example:
#   scripts/vis/screenshot.sh 4 /tmp/my-run.png

set -euo pipefail

DELAY="${1:-2}"
OUTPUT="${2:-/tmp/vis-screenshot.png}"

# Validate that DELAY is a positive number (integer or decimal).
if ! [[ "${DELAY}" =~ ^[0-9]+(\.[0-9]+)?$ ]]; then
    echo "[vis/screenshot.sh] ERROR: delay must be a non-negative number, got '${DELAY}'" >&2
    exit 2
fi

echo "[vis/screenshot.sh] delay=${DELAY}s  output=${OUTPUT}"

# Ensure we run from the repo root so cargo can find the workspace.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
cd "${REPO_ROOT}"

RUN_DIR="${GBP_VERIFY_RUN_DIR:-${REPO_ROOT}/tmp/browser-screenshot-$$}"
SIM_PORT="${SIM_PORT:-3217}"
WEB_PORT="${WEB_PORT:-4217}"
VERIFY="${REPO_ROOT}/.github/skills/verify-gbp-trajectory-planner/scripts/verify_web_stack.py"

cleanup() {
    python3 "${VERIFY}" cleanup --run-dir "${RUN_DIR}" >/dev/null 2>&1 || true
}
trap cleanup EXIT

python3 "${VERIFY}" launch \
    --run-dir "${RUN_DIR}" \
    --scenario config/scenarios/merge.toml \
    --port "${SIM_PORT}" \
    --web-port "${WEB_PORT}"
sleep "${DELAY}"
python3 "${VERIFY}" doctor --run-dir "${RUN_DIR}"
python3 "${VERIFY}" drive-pause-resume --run-dir "${RUN_DIR}"
mkdir -p "$(dirname "${OUTPUT}")"
cp "${RUN_DIR}/viewer.png" "${OUTPUT}"

if [[ -f "${OUTPUT}" ]]; then
    echo "[vis/screenshot.sh] screenshot saved to ${OUTPUT}"
else
    echo "[vis/screenshot.sh] WARNING: viewer run exited but '${OUTPUT}' was not found" >&2
    exit 1
fi
