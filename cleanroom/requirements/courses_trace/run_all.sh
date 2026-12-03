#!/bin/bash
# Run the course notebooks marked "run" through trace_notebook.py, two at a time.
#   run_all.sh OUT_DIR [--plain]
# From the worktree root; python-control comes from $EXTRA_SITE when set.
set -u
OUT=$1; shift
MODE=${1:-}
HERE=$(cd "$(dirname "$0")" && pwd)
export MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy MINILINK_ROOT=$PWD COVERAGE_CORE=sysmon
export PYTHONPATH=$PWD${EXTRA_SITE:+:$EXTRA_SITE}
mkdir -p "$OUT"
grep ' run$' "$HERE/notebooks.txt" | awk '{print $2}' | \
  xargs -P 2 -I{} bash -c 'n=$(basename {}); timeout 1300 python '"$HERE"'/trace_notebook.py /home/user/teaching/{}.ipynb '"$OUT"'/$n.json '"$MODE"' --timeout 1200 > '"$OUT"'/$n.log 2>&1; echo "$(tail -1 '"$OUT"'/$n.log)"'
