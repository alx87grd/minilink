#!/bin/bash
# Run the course notebooks marked "run" in notebooks.txt through trace_notebook.py, two at a time.
#   run_all.sh OUT_DIR [--plain] [NAME_FILTER]
# From the worktree root; python-control comes from $EXTRA_SITE when set. A notebook's extra
# flags (after "run" in notebooks.txt) are passed on.
set -u
OUT=$1
MODE=${2:-}
FILTER=${3:-.}
HERE=$(cd "$(dirname "$0")" && pwd)
export MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy MINILINK_ROOT=$PWD COVERAGE_CORE=sysmon
export PYTHONPATH=$PWD${EXTRA_SITE:+:$EXTRA_SITE}
export HERE OUT MODE
mkdir -p "$OUT"
awk '$3 == "run"' "$HERE/notebooks.txt" | grep -E "$FILTER" | cut -d' ' -f2,4- | \
  xargs -P 2 -L 1 bash -c 'n=$(basename "$0"); timeout 1300 python "$HERE/trace_notebook.py" "/home/user/teaching/$0.ipynb" "$OUT/$n.json" $MODE "$@" --timeout 1200 > "$OUT/$n.log" 2>&1; tail -1 "$OUT/$n.log"'
