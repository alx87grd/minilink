#!/bin/bash
# The size of a built wheel: today's (measured), and two trees built from the prototype (constructed).
# Usage, from the worktree root: cleanroom/round3/stress-speed/wheel_size.sh
# Each tree is today's commit (git archive), built with hatchling as pyproject.toml says
# (packages = ["minilink"], experimental excluded), in a build venv in the scratchpad.
#   today:       the tree as it is;
#   spine:       the modules stages C1 and C2 replace removed (BORROWED.md §1), the integrated
#                package's spine, planners, optimization and control added as minilink/_integrated
#                (activate.py left out: it exists to run the prototype beside today's code);
#   +graphics:   also graphical/ reduced to what the integrated graphics keeps (the catalog skins,
#                the meshes and their STL files, the primitives the skins return, the colour maps)
#                and the integrated graphics added.
# The two constructed trees do not import: they are files laid out as a package built from the
# prototype would hold them, so their size is an estimate of such a wheel.
set -e
HERE=$PWD/cleanroom/round3/stress-speed
S=/tmp/claude-0/-home-user/dfb4c979-17e1-5b10-81db-997529f6e1ca/scratchpad/stress-speed
PY=$S/buildenv/bin/python
OUT=$HERE/wheel_size.txt
rm -rf $S/wheels && mkdir -p $S/wheels/dist
build() {  # build <name>: the tree in $S/wheels/<name>
  (cd $S/wheels/$1 && SETUPTOOLS_SCM_PRETEND_VERSION=0.0.0 $PY -m build --wheel --no-isolation -o $S/wheels/dist/$1 > /dev/null 2>&1)
  whl=$(ls $S/wheels/dist/$1/*.whl)
  python - "$1" "$whl" >> $OUT <<'EOF'
import sys, zipfile
name, path = sys.argv[1:]
z = zipfile.ZipFile(path)
py = [i for i in z.infolist() if i.filename.endswith(".py")]
import os
print(f"{name:10s} wheel {os.path.getsize(path):>9,d} B   files {len(z.infolist()):4d}   "
      f".py {len(py):4d} files, {sum(i.compress_size for i in py):>9,d} B compressed, "
      f"{sum(i.file_size for i in py):>10,d} B unpacked   "
      f"all unpacked {sum(i.file_size for i in z.infolist()):>10,d} B")
EOF
}
fresh() { mkdir -p $S/wheels/$1 && git archive HEAD -- pyproject.toml README.md LICENSE minilink | tar -x -C $S/wheels/$1; }

echo "Built $(date -u +%F) from $(git rev-parse --short HEAD), hatchling $($PY -c 'import hatchling.__about__ as a; print(a.__version__)')" > $OUT
fresh today; build today

# The spine, the planners, optimization and control (BORROWED.md §1)
fresh spine
M=$S/wheels/spine/minilink
rm -rf $M/core/system.py $M/core/diagram.py $M/core/compile $M/core/discrete \
  $M/dynamics/abstraction/state_space.py $M/analysis/discretization.py \
  $M/simulation/simulator.py $M/simulation/solvers $M/simulation/static_simulator.py \
  $M/simulation/time_grid.py $M/simulation/input_coercion.py $M/simulation/solver_warnings.py \
  $M/simulation/sim_reporting.py $M/simulation/discrete $M/simulation/realtime/simulator.py \
  $M/planning/evaluator.py \
  $M/planning/dynamic_programming/{dp,dp_jax,discretizer,lookup_policy,progress,lqr}.py \
  $M/planning/search/{rrt,extenders}.py \
  $M/planning/trajectory_optimization/{path_integral,planner,compiled,direct_collocation,multiple_shooting,shooting,transcription}.py \
  $M/planning/trajectory_optimization/mpc/viz.py $M/optimization
mkdir -p $M/_integrated
(cd cleanroom/integrated/integrated && tar -c --exclude=__pycache__ --exclude=graphics --exclude=activate.py . ) | tar -x -C $M/_integrated
build spine

# Also graphics: graphical/ down to the skins, the meshes, the primitives and the colour maps
cp -r $S/wheels/spine $S/wheels/graphics
G=$S/wheels/graphics/minilink/graphical
find $G -mindepth 1 -maxdepth 1 ! -name catalog ! -name assets ! -name meshes.py ! -name colormaps.py \
  ! -name __init__.py ! -name animation -exec rm -rf {} +
find $G/animation -mindepth 1 -maxdepth 1 ! -name primitives.py ! -name __init__.py -exec rm -rf {} +
(cd cleanroom/integrated/integrated && tar -c --exclude=__pycache__ graphics) | tar -x -C $S/wheels/graphics/minilink/_integrated
build graphics
cat $OUT
