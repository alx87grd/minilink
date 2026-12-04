#!/bin/bash
# The examples' and course notebooks' wall times, today against the integrated prototype, alternated.
# Usage, from the worktree root: cleanroom/round3/stress-speed/walls.sh <list> <reps> [timeout_s]
# Each case runs once per side per repetition, the two sides back to back, the order swapped at
# every repetition (A B, B A, A B, ...), one process at a time. Each run goes through stage C3's
# run_case.py (headless, seeded, live sessions with no renderer and tf = 2 s); its JSON holds
# wall_s (the script's own run, imports inside the script included, the harness's set-up and the
# fingerprint excluded). The process's total time is appended to walls.tsv beside it.
# Run pinned to two cores (taskset -c 0,1), the profiling on the other two.
# BLOCK=blocked_finder runs with JAX absent (stage D1's finder); set RUNS=runs_nojax TSV=walls_nojax.tsv.
# The TSV is written in the scratchpad while the sweep runs (a commit beside a file being written
# would block the rebase), then copied here.
LIST=$1; REPS=${2:-3}; TIMEOUT=${3:-1200}
HERE=cleanroom/round3/stress-speed
C3=cleanroom/round3/integrate-sweep
D1=cleanroom/round3/stress-invariants
EXPORTS=${EXPORTS:-/tmp/claude-0/-home-user/dfb4c979-17e1-5b10-81db-997529f6e1ca/scratchpad/r3sweep}
SCRATCH=/tmp/claude-0/-home-user/dfb4c979-17e1-5b10-81db-997529f6e1ca/scratchpad/stress-speed
RUNS=$SCRATCH/${RUNS:-runs}  # the fingerprints are large: kept in the scratchpad
TSV=$SCRATCH/${TSV:-walls.tsv}  # one line per run, copied beside this script when the sweep ends
EXTRA=""; [ -n "$BLOCK" ] && EXTRA=$PWD/$D1/$BLOCK:
export MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy PYTHONPATH=$EXTRA$PWD
one() {  # one <case> <side> <rep>
  local case=$1 side=$2 rep=$3 src=$1
  if [[ $case == adapted:* ]]; then case=${case#adapted:}; src=$case
    [ $side = integrated ] && src=$C3/adapted/$(basename $case); fi
  [[ $src == teaching/* ]] && src=$EXPORTS/$case
  name=$(echo $case | tr / _ | sed 's/\.[a-z]*$//')
  out=$RUNS/$side/${name}_r$rep
  flag=""; [ $side = integrated ] && flag=--integrated
  t0=$(date +%s.%N)
  timeout $TIMEOUT python $C3/run_case.py $src $out $flag > $out.log 2>&1; code=$?
  t1=$(date +%s.%N)
  wall=$(python -c "import json; d=json.load(open('$out.json')); print(d['wall_s'], d['status'])" 2>/dev/null || echo "nan failed")
  printf "%s\t%s\t%s\t%s\t%.2f\t%s\t%s\n" $name $side $rep "$(echo $wall | cut -d' ' -f1)" $(echo "$t1 - $t0" | bc) "$(echo $wall | cut -d' ' -f2)" $code | tee -a $TSV
  rm -f $out.npz
}
mkdir -p $RUNS/today $RUNS/integrated
for rep in $(seq 1 $REPS); do
  grep -v '^#' $HERE/$LIST | while read case; do
    if [ $((rep % 2)) = 1 ]; then one $case today $rep; one $case integrated $rep
    else one $case integrated $rep; one $case today $rep; fi
  done
done
cp $TSV $HERE/
