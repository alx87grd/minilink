#!/bin/bash
# Run every case of a list, two at a time, today's library or the integrated prototype.
# Usage (from the worktree root): cleanroom/round3/integrate-planners/sweep.sh cases.txt today|integrated [timeout_s]
# A "teaching/" case is read from teaching's origin/dev-alex, exported to $TEACHING.
LIST=$1; MODE=$2; TIMEOUT=${3:-900}
HERE=cleanroom/round3/integrate-planners
TEACHING=${TEACHING:-/tmp/claude-0/-home-user/dfb4c979-17e1-5b10-81db-997529f6e1ca/scratchpad/teaching}
export MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy PYTHONPATH=$PWD
FLAG=""; [ "$MODE" = integrated ] && FLAG=--integrated
run() {
  case=$1; src=$case
  # "adapted:<case>": the copy under adapted/ (a call edited for a pick), saved under the case's name
  if [[ $case == adapted:* ]]; then case=${case#adapted:}; src=$HERE/adapted/$(basename $case)
  elif [[ $case == teaching/* ]]; then src=$TEACHING/${case#teaching/}; fi
  out=$HERE/runs/$MODE/$(echo $case | tr / _ | sed 's/\.[a-z]*$//')
  timeout $TIMEOUT python $HERE/run_case.py $src $out $FLAG > $out.log 2>&1 || echo "exit $? (timeout=124)" >> $out.log
  tail -1 $out.log | head -c 300; echo
}
export -f run; export HERE TEACHING MODE FLAG TIMEOUT
mkdir -p $HERE/runs/$MODE
grep -v '^#' $HERE/$LIST | xargs -P 2 -I{} bash -c 'run {}'
