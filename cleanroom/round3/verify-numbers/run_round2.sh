#!/usr/bin/env bash
# Rerun every round-2 test script on today's tree, one at a time, headless, each under a timeout.
#
#     bash cleanroom/round3/verify-numbers/run_round2.sh [batch ...]
#
# Run from the worktree root. Each script's output lands in reruns/round2/<batch>/<name>.txt,
# beside an "exit N" line. The two graphics scripts that write into their own folder
# (test_3d_matplotlib, test_nested_diagram) run from a copy in a mirror tree in the scratchpad,
# so round 2's folder is not touched. The PYTHONPATH of each script is the one its docstring states.
set -u
ROOT=$PWD
OUT=$ROOT/cleanroom/round3/verify-numbers/reruns/round2
SCRATCH=${SCRATCH:-/tmp/claude-0/-home-user/dfb4c979-17e1-5b10-81db-997529f6e1ca/scratchpad/r3}
export MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy
J=/home/user/jaxnet
R2=cleanroom/round2

run() {  # batch name timeout pythonpath command...
    local batch=$1 name=$2 limit=$3 path=$4
    shift 4
    mkdir -p "$OUT/$batch"
    local start=$SECONDS
    PYTHONPATH=$path timeout "$limit" "$@" >"$OUT/$batch/$name.txt" 2>&1
    echo "exit $? ($((SECONDS - start)) s)" >>"$OUT/$batch/$name.txt"
    echo "$batch/$name: $(tail -n 1 "$OUT/$batch/$name.txt")"
}

WANTED="${*:-}"

if [[ -z "$WANTED" || " $WANTED " == *" core-1 "* ]]; then
    run core-1 test_compile_forms 1800 "$ROOT:$ROOT/cleanroom/core-b/prototype" python $R2/core-1/test_compile_forms.py
    run core-1 test_jaxnet_sampled 1800 "$ROOT:$ROOT/cleanroom/core-a:$J" python $R2/core-1/test_jaxnet_sampled.py
    run core-1 test_nested_reference 1800 "$ROOT:$ROOT/cleanroom/core-b/prototype" python $R2/core-1/test_nested_reference.py
    run core-1 test_numpy_speed 1800 "$ROOT" python $R2/core-1/test_numpy_speed.py
    run core-1 test_running_cost 1800 "$ROOT" python $R2/core-1/test_running_cost.py
    run core-1 test_shared_part 1800 "$ROOT:$ROOT/cleanroom/core-a" python $R2/core-1/test_shared_part.py
fi
if [[ -z "$WANTED" || " $WANTED " == *" core-2 "* ]]; then
    run core-2 count_output_dependencies 600 "$ROOT" python $R2/core-2/count_output_dependencies.py
    run core-2 test_linear_one_class 1800 "$ROOT" python $R2/core-2/test_linear_one_class.py
    run core-2 test_loop_disturbance_noise 1800 "$ROOT" python $R2/core-2/test_loop_disturbance_noise.py
    run core-2 test_mechanical_child 1800 "$ROOT:$J" python $R2/core-2/test_mechanical_child.py
    run core-2 test_merge_rule_plant_box 1800 "$ROOT" python $R2/core-2/test_merge_rule_plant_box.py
fi
if [[ -z "$WANTED" || " $WANTED " == *" rules-sim "* ]]; then
    for name in test_constant_u test_host_tick_seam test_mppi_exit_rule test_presets test_released_key test_static_leaf; do
        run rules-sim $name 1800 "$ROOT" python $R2/rules-sim/$name.py
    done
fi
if [[ -z "$WANTED" || " $WANTED " == *" trajopt "* ]]; then
    run trajopt test_failure_switch 1800 "$ROOT" python $R2/trajopt/test_failure_switch.py
    run trajopt test_multiple_shooting 1800 "$ROOT" python $R2/trajopt/test_multiple_shooting.py
fi
if [[ -z "$WANTED" || " $WANTED " == *" control "* ]]; then
    run control test_drone_analysis 1800 "$ROOT" python $R2/control/test_drone_analysis.py
    run control test_minimal_jaxnet 1800 "$ROOT:$J" python $R2/control/test_minimal_jaxnet.py
    run control test_one_trajectory_feedback 1800 "$ROOT" python $R2/control/test_one_trajectory_feedback.py
    run control test_place_repeated 1800 "$ROOT" python $R2/control/test_place_repeated.py
    run control usage2 1800 "$ROOT" python $R2/control/usage2.py
fi
if [[ -z "$WANTED" || " $WANTED " == *" graphics "* ]]; then
    MIRROR=$SCRATCH/mirror
    mkdir -p "$MIRROR/cleanroom/round2/graphics"
    for link in minilink examples tutorials docs; do ln -sfn "$ROOT/$link" "$MIRROR/$link"; done
    ln -sfn "$ROOT/cleanroom/graphics" "$MIRROR/cleanroom/graphics"
    cp $R2/graphics/*.py "$MIRROR/cleanroom/round2/graphics/"
    run graphics test_3d_matplotlib 1800 "$ROOT" python "$MIRROR/cleanroom/round2/graphics/test_3d_matplotlib.py"
    run graphics test_live_plot 1800 "$ROOT" python $R2/graphics/test_live_plot.py
    run graphics test_meshcat_live 1800 "$ROOT:$J" python $R2/graphics/test_meshcat_live.py
    run graphics test_nested_diagram 1800 "$ROOT:$J" python "$MIRROR/cleanroom/round2/graphics/test_nested_diagram.py"
    run graphics test_render_one_frame 1800 "$ROOT:$J" python $R2/graphics/test_render_one_frame.py
fi
if [[ -z "$WANTED" || " $WANTED " == *" planners "* ]]; then
    # One cold process each, in round 2's order (results/*.txt); vi_engines once a side, not twice
    run planners finite_horizon 1800 "$ROOT" python $R2/planners/finite_horizon.py
    run planners rrt_nearest-brute_force 1800 "$ROOT" python $R2/planners/rrt_nearest.py brute_force 3000
    run planners rrt_nearest-kd_tree 1800 "$ROOT" python $R2/planners/rrt_nearest.py kd_tree 3000
    for mode in numpy proto jax loop; do
        run planners vi_engines-$mode 1800 "$ROOT" python $R2/planners/vi_engines.py $mode
    done
    run planners vi_min_time-jax 1800 "$ROOT" python $R2/planners/vi_min_time.py jax
    run planners vi_min_time-proto 1800 "$ROOT" python $R2/planners/vi_min_time.py proto
    run planners vi_cartpole-jax-small 1800 "$ROOT" python $R2/planners/vi_cartpole.py jax 11,21,11,21 50
    run planners vi_cartpole-numpy-small 1800 "$ROOT" python $R2/planners/vi_cartpole.py numpy 11,21,11,21 50
    run planners vi_cartpole-proto-small 1800 "$ROOT" python $R2/planners/vi_cartpole.py proto 11,21,11,21 50
    run planners vi_cartpole-proto-medium 1800 "$ROOT" python $R2/planners/vi_cartpole.py proto 21,31,21,31 20
    run planners vi_cartpole-jax-large 1800 "$ROOT" python $R2/planners/vi_cartpole.py jax 31,51,31,51 20
fi
if [[ -z "$WANTED" || " $WANTED " == *" synthesis "* ]]; then
    run synthesis totals_r2 120 "$ROOT" python $R2/synthesis/totals_r2.py
fi
