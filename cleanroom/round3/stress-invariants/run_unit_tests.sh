#!/bin/bash
# Today's unit tests of the invariants (shared parameters, diagrams, composition), on either side.
# Usage, from the worktree root: cleanroom/round3/stress-invariants/run_unit_tests.sh today|integrated <test files...>
MODE=$1; shift
HERE=$PWD/cleanroom/round3/stress-invariants
export MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy PYTHONPATH=$PWD:$PWD/cleanroom/round3/integrate-sweep
PLUGIN=""; [ "$MODE" = integrated ] && PLUGIN="-p integrated_plugin"
for f in "$@"; do
  name=$(basename $f .py)
  timeout 3600 python -m pytest $f -q -n 2 -p no:cacheprovider $PLUGIN -rf > $HERE/pytest/$name.$MODE.log 2>&1
  echo "exit $?" >> $HERE/pytest/$name.$MODE.log
  tail -2 $HERE/pytest/$name.$MODE.log
done
