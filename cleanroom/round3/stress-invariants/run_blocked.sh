#!/bin/bash
# Run a script with JAX blocked (blocked/sitecustomize.py puts sys.modules["jax"] = None).
# Usage, from the worktree root: cleanroom/round3/stress-invariants/run_blocked.sh <script> [args...]
HERE=cleanroom/round3/stress-invariants
export MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy PYTHONPATH=$PWD/$HERE/blocked:$PWD
python -c "import jax" 2>/dev/null && { echo "JAX not blocked"; exit 2; }
exec python "$@"
