#!/bin/bash
# The examples and course notebooks with JAX blocked (BLOCK=blocked_finder, the default: JAX absent;
# BLOCK=blocked: sys.modules["jax"] = None), on either side,
# through stage C3's run_case.py; outputs under runs_blocked/<side>/.
# Usage, from the worktree root: cleanroom/round3/stress-invariants/sweep_blocked.sh today|integrated [timeout_s]
MODE=$1; TIMEOUT=${2:-900}
HERE=cleanroom/round3/stress-invariants
C3=cleanroom/round3/integrate-sweep
EXPORTS=${EXPORTS:-/tmp/claude-0/-home-user/dfb4c979-17e1-5b10-81db-997529f6e1ca/scratchpad/r3sweep}
BLOCK=${BLOCK:-blocked_finder}
export MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy PYTHONPATH=$PWD/$HERE/$BLOCK:$PWD
FLAG=""; [ "$MODE" = integrated ] && FLAG=--integrated
run() {
  case=$1; src=$case
  if [[ $case == adapted:* && $MODE != integrated ]]; then case=${case#adapted:}; src=$case; fi
  if [[ $case == adapted:* ]]; then case=${case#adapted:}; src=$C3/adapted/$(basename $case); fi
  if [[ $src == teaching/* ]]; then src=$EXPORTS/$case; fi
  out=$HERE/${RUNS:-runs_blocked}/$MODE/$(echo $case | tr / _ | sed 's/\.[a-z]*$//')
  timeout $TIMEOUT python $C3/run_case.py $src $out $FLAG > $out.log 2>&1 || echo "exit $? (timeout=124)" >> $out.log
  echo "$case: $(python -c "import json,sys; d=json.load(open('$out.json')); print(d['status'], (d.get('error') or '').strip().splitlines()[-1][:160] if d.get('error') else '')" 2>/dev/null || tail -1 $out.log)"
}
export -f run; export HERE C3 EXPORTS MODE FLAG TIMEOUT
mkdir -p $HERE/${RUNS:-runs_blocked}/$MODE
grep -v '^#' $HERE/${CASES:-cases_blocked.txt} | xargs -P ${JOBS:-2} -I{} bash -c 'run {}'
