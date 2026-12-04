#!/bin/bash
# jaxnet's test suite (it mirrors each demo headless) on today's library or the integrated prototype.
# Usage (from the worktree root): cleanroom/round3/integrate-sweep/jaxnet_tests.sh today|integrated
MODE=$1; HERE=$PWD/cleanroom/round3/integrate-sweep
EXPORTS=${EXPORTS:-/tmp/claude-0/-home-user/dfb4c979-17e1-5b10-81db-997529f6e1ca/scratchpad/r3sweep}
export MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy PYTHONPATH=$PWD:$EXPORTS/jaxnet:$HERE
PLUGIN=""; [ "$MODE" = integrated ] && PLUGIN="-p integrated_plugin"
mkdir -p $HERE/runs/jaxnet_pytest
cd $EXPORTS/jaxnet && timeout 5400 python -m pytest tests -q -n ${JOBS:-2} -p no:cacheprovider $PLUGIN \
  --junitxml=$HERE/runs/jaxnet_pytest/$MODE.xml --durations=0 > $HERE/runs/jaxnet_pytest/$MODE.log 2>&1
echo "exit $?" >> $HERE/runs/jaxnet_pytest/$MODE.log
tail -3 $HERE/runs/jaxnet_pytest/$MODE.log
