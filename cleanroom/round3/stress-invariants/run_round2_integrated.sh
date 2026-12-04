#!/usr/bin/env bash
# Round 2's test scripts with the integrated prototype activated (activate_run.py), one at a time,
# each under a timeout. Today's outputs are stage B1's reruns (verify-numbers/reruns/round2/).
# Usage, from the worktree root: cleanroom/round3/stress-invariants/run_round2_integrated.sh
set -u
ROOT=$PWD
HERE=$ROOT/cleanroom/round3/stress-invariants
OUT=$HERE/round2_on_integrated
export MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy
J=/home/user/jaxnet
R2=cleanroom/round2
run() {  # batch name timeout pythonpath script args...
    local batch=$1 name=$2 limit=$3 path=$4
    shift 4
    mkdir -p "$OUT/$batch"
    local start=$SECONDS
    PYTHONPATH=$path timeout "$limit" python $HERE/activate_run.py "$@" >"$OUT/$batch/$name.txt" 2>&1
    echo "exit $? ($((SECONDS - start)) s)" >>"$OUT/$batch/$name.txt"
    echo "$batch/$name: $(tail -n 1 "$OUT/$batch/$name.txt")"
}
run core-1 test_compile_forms 1800 "$ROOT:$ROOT/cleanroom/core-b/prototype" $R2/core-1/test_compile_forms.py
run core-1 test_jaxnet_sampled 1800 "$ROOT:$ROOT/cleanroom/core-a:$J" $R2/core-1/test_jaxnet_sampled.py
run core-1 test_nested_reference 1800 "$ROOT:$ROOT/cleanroom/core-b/prototype" $R2/core-1/test_nested_reference.py
run core-1 test_running_cost 1800 "$ROOT" $R2/core-1/test_running_cost.py
run core-1 test_shared_part 1800 "$ROOT:$ROOT/cleanroom/core-a" $R2/core-1/test_shared_part.py
run core-2 count_output_dependencies 600 "$ROOT" $R2/core-2/count_output_dependencies.py
run core-2 test_linear_one_class 1800 "$ROOT" $R2/core-2/test_linear_one_class.py
run core-2 test_loop_disturbance_noise 1800 "$ROOT" $R2/core-2/test_loop_disturbance_noise.py
run core-2 test_mechanical_child 1800 "$ROOT:$J" $R2/core-2/test_mechanical_child.py
run core-2 test_merge_rule_plant_box 1800 "$ROOT" $R2/core-2/test_merge_rule_plant_box.py
for name in test_constant_u test_host_tick_seam test_mppi_exit_rule test_presets test_released_key test_static_leaf; do
    run rules-sim $name 1800 "$ROOT" $R2/rules-sim/$name.py
done
run trajopt test_failure_switch 1800 "$ROOT" $R2/trajopt/test_failure_switch.py
run trajopt test_multiple_shooting 1800 "$ROOT" $R2/trajopt/test_multiple_shooting.py
run control test_drone_analysis 1800 "$ROOT" $R2/control/test_drone_analysis.py
run control test_minimal_jaxnet 1800 "$ROOT:$J" $R2/control/test_minimal_jaxnet.py
run control test_one_trajectory_feedback 1800 "$ROOT" $R2/control/test_one_trajectory_feedback.py
run control test_place_repeated 1800 "$ROOT" $R2/control/test_place_repeated.py
run planners finite_horizon 1800 "$ROOT" $R2/planners/finite_horizon.py
run planners vi_engines-numpy 1800 "$ROOT" $R2/planners/vi_engines.py numpy
run planners vi_engines-loop 1800 "$ROOT" $R2/planners/vi_engines.py loop
run planners vi_min_time-proto 1800 "$ROOT" $R2/planners/vi_min_time.py proto
