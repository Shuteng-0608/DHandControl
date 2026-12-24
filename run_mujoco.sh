#!/usr/bin/env bash
# Run from any directory. Teleoperation always selects the MuJoCo backend.
set -euo pipefail
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
mode=teleop
case "${1:-}" in
    teleop|pose|interaction) mode="$1"; shift ;;
esac
case "$mode" in
    pose) entry=run_simulation.py ;;
    interaction) entry=run_interaction.py ;;
    teleop) entry=run_teleop.py ;;
esac

# Preserve explicit interpreter overrides. The oneway venv inherits DHand
# and also supplies the optional Vision Pro SDK on the original workstation.
selected="${DHAND_PYTHON:-}"
if [[ "$mode" == teleop ]]; then
    selected="${DHAND_TELEOP_PYTHON:-$selected}"
fi
if [[ -z "$selected" ]]; then
    imports="import numpy, mujoco"
    for arg in "$@"; do
        if [[ "$arg" == --avp-ip || "$arg" == --avp-ip=* ]]; then
            imports="$imports; from avp_stream import VisionProStreamer"
        fi
    done
    for candidate in "$project/.venv/bin/python" "$HOME/.venvs/dhand-oneway/bin/python" \
                     python3 "$HOME/miniconda3/envs/DHand/bin/python"; do
        if "$candidate" -c "$imports" >/dev/null 2>&1; then
            selected="$candidate"
            break
        fi
    done
fi
if [[ -z "$selected" ]]; then
    echo "Set DHAND_PYTHON to a Python interpreter supporting: $imports" >&2
    exit 1
fi
exec "$selected" "$project/simulation/$entry" "$@"
