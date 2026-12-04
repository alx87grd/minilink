#!/bin/bash
# Run bench_hot.py's benches in fresh processes, today and the integrated prototype alternated.
# Usage, from the worktree root: cleanroom/round3/stress-speed/run_hot.sh "<bench> <reps>; ..." [label]
#   e.g. run_hot.sh "f_numpy 5; vi_jax 3" jax
# Each repetition runs the bench once per side, the order swapped at every repetition (A B, B A, ...);
# one process at a time. BLOCK=blocked_finder runs with JAX absent (stage D1's finder).
# Outputs: hot/<label>/<bench>.<side>.r<rep>.json, and one line per run in hot/<label>.tsv, written
# in the scratchpad while the run goes and copied beside this script at its end.
SPEC=$1; LABEL=${2:-jax}
HERE=cleanroom/round3/stress-speed
D1=cleanroom/round3/stress-invariants
EXTRA=""; [ -n "$BLOCK" ] && EXTRA=$PWD/$D1/$BLOCK:
export MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy PYTHONPATH=$EXTRA$PWD
SCRATCH=/tmp/claude-0/-home-user/dfb4c979-17e1-5b10-81db-997529f6e1ca/scratchpad/stress-speed
OUT=$SCRATCH/hot/$LABEL; mkdir -p $OUT
one() {  # one <bench> <side> <rep>
  flag=""; [ $2 = integrated ] && flag=--integrated
  timeout ${TIMEOUT:-1800} python $HERE/bench_hot.py $1 $flag --out $OUT/$1.$2.r$3.json > /dev/null 2> $OUT/$1.$2.r$3.err
  python - $OUT/$1.$2.r$3.json $1 $2 $3 >> $SCRATCH/hot/$LABEL.tsv <<'EOF' || echo -e "$1\t$2\t$3\tfailed" >> $SCRATCH/hot/$LABEL.tsv
import json, sys
d = json.load(open(sys.argv[1]))
print("\t".join([sys.argv[2], sys.argv[3], sys.argv[4], f"{d['cold_s']:.4f}",
                 "nan" if d["warm_s"] is None else f"{d['warm_s']:.4f}", repr(d["value"]), json.dumps(d["info"])]))
EOF
  tail -1 $SCRATCH/hot/$LABEL.tsv
}
echo "$SPEC" | tr ';' '\n' | while read bench reps; do
  [ -z "$bench" ] && continue
  for rep in $(seq 1 $reps); do
    if [ $((rep % 2)) = 1 ]; then one $bench today $rep; one $bench integrated $rep
    else one $bench integrated $rep; one $bench today $rep; fi
  done
done
mkdir -p $HERE/hot && cp -r $SCRATCH/hot/$LABEL $SCRATCH/hot/$LABEL.tsv $HERE/hot/
