#!/bin/bash
# Run every case of a list, two at a time, on today's library or the integrated prototype.
# Usage (from the worktree root): cleanroom/round3/integrate-sweep/sweep.sh <list> today|integrated|graphics [timeout_s]
# graphics: today's library with the integrated graphics only (run_case.py --graphics-only).
# Case prefixes: "teaching/", "workbench/", "jaxnet/" read from the exports under $EXPORTS
# (teaching origin/dev-alex e5dbe80, workbench origin/dev-alex f6d494a, jaxnet dev 9ca39b3);
# "jaxnet_case:<demo>" runs jaxnet's demo as its test does (jaxnet_cases/<demo>.py, the test's tf);
# "adapted:<case>" runs the copy under adapted/ (a call edited for a pick), saved under the case's name.
LIST=$1; MODE=$2; TIMEOUT=${3:-900}  # JOBS (default 2) runs in parallel
HERE=cleanroom/round3/integrate-sweep
EXPORTS=${EXPORTS:-/tmp/claude-0/-home-user/dfb4c979-17e1-5b10-81db-997529f6e1ca/scratchpad/r3sweep}
export MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy PYTHONPATH=$PWD:$EXPORTS/jaxnet
FLAG=""; [ "$MODE" = integrated ] && FLAG=--integrated; [ "$MODE" = graphics ] && FLAG=--graphics-only
run() {
  case=$1; src=$case
  # Today's library runs the original of an adapted case
  if [[ $case == adapted:* && $MODE != integrated ]]; then case=${case#adapted:}; src=$case; fi
  if [[ $case == adapted:* ]]; then case=${case#adapted:}; src=$HERE/adapted/$(basename $case)
  elif [[ $case == jaxnet_case:* ]]; then case=jaxnet/${case#jaxnet_case:}; src=$HERE/jaxnet_cases/${case#jaxnet/}.py
  fi
  if [[ $src == teaching/* || $src == workbench/* || $src == jaxnet/* ]]; then src=$EXPORTS/$case; fi
  out=$HERE/runs/$MODE/$(echo $case | tr / _ | sed 's/\.[a-z]*$//')
  timeout $TIMEOUT python $HERE/run_case.py $src $out $FLAG > $out.log 2>&1 || echo "exit $? (timeout=124)" >> $out.log
  tail -1 $out.log | head -c 300; echo
}
export -f run; export HERE EXPORTS MODE FLAG TIMEOUT
mkdir -p $HERE/runs/$MODE
grep -v '^#' $HERE/$LIST | xargs -P ${JOBS:-2} -I{} bash -c 'run {}'
