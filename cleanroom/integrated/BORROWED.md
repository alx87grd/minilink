# The integrated prototype: what it takes from today's minilink

The integrated prototype (`cleanroom/integrated/integrated/`) is the round-2 picks joined into
one package. A script runs on it unchanged:

```bash
# from the worktree root
MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy PYTHONPATH=$PWD \
    python cleanroom/round3/integrate-spine/run_case.py examples/pendulum_pid_autotuning.py out/pid --integrated
```

or, in any script, before the first minilink import:

```python
import sys; sys.path.insert(0, "cleanroom/integrated")
import integrated.activate; integrated.activate.install()
```

`install()` puts an import finder first on `sys.meta_path`. An import of a module named in
`activate.ALIASES` returns the integrated module. A few functions inside borrowed modules are
replaced (`activate.PATCHES`). Every other minilink module is today's, **borrowed**. It runs on
the integrated base classes, because the names it imports from the spine resolve to them.

This list is what later stages shrink. Each row names the stage expected to replace the module,
or says it stays as part of a pick. Code lines are counted with check-1's counter
(`cleanroom/check-1/count.py`); the counts are in `cleanroom/round3/integrate-spine/lines.txt`.

## 1. Replaced by the integrated package (stage C1)

| Today's module | Integrated module | Integrated code lines | Today's code lines it stands for |
| --- | --- | ---: | ---: |
| `minilink.core.system`, `core.discrete.step_system` | `core/system.py` | 276 | in 3,998 (core) |
| `minilink.core.diagram`, `core.discrete.step_diagram` | `core/diagram.py` | 90 | in 3,998 |
| `minilink.core.compile.compiler` (entry points) | `core/compiler.py` → `core/compile.py` | 19 + 609 | in 3,998 |
| `minilink.core.discrete.sampled_system`, `sampled_diagram`, `minilink.analysis.discretization` | `core/sampled.py`, `core/discrete.py` | 102 | in 3,998 |
| `minilink.dynamics.abstraction.state_space` | `core/linear.py` | 199 | in 3,998 |
| `minilink.simulation.simulator` | `simulation/simulator.py` | 205 | in 1,563 (simulation) |
| `minilink.simulation.realtime.simulator` | `simulation/realtime.py` | 120 | in 1,563 |
| `minilink.planning.evaluator` (the judge) | `judge.py` | 251 | 840 |
| (the activation) | `activate.py` | 146 | — |

Today's side, measured with the same counter:
- core: 3,998 code lines (`core/system.py`, `core/diagram.py`, `core/compile/`, `core/discrete/`,
  `state_space.py`);
- simulation: 1,563 (the simulator, the solver classes, the static simulator, the grid, the
  input coercion, the warnings, the report, the clock runner, the live simulator);
- the judge: 840 (`planning/evaluator.py`).

The integrated package is 2,017 code lines (1,871 without the activation).

The trap in the harness (`run_case.py`, `todays_compile_used`) wraps today's plan builders and
evaluator classes. It records no use of them in any integrated run: every compile in those runs is
the integrated one.

## 2. Functions replaced inside borrowed modules (`activate.PATCHES`)

| Borrowed module | Function | Why |
| --- | --- | --- |
| `core.closed_loop` | `on_the_loop_clock` | The plant is not wrapped as `SampledSystem(kind="plant")`: the compile integrates it inside each tick (round 2, core 3a). |
| `core.closed_loop` | `check_measurement` | A controller that reads `x` closes on the plant's state with no `x` port: `expose_state` goes (round 2, ports). |
| `core.wiring` | `feedthrough_inputs` | A wire from the implicit state port `x` breaks a feedthrough path. |
| `core.assembly`, `core.closed_loop`, `core.operators` | `algebra_of` | A clocked operand beside a continuous plant makes the sampled loop, with no wrapper. |
| `analysis.derivatives`, `analysis.linearization` | `jacobian` | Every derivative of the analysis verbs comes from the one compile's `jacobian`. |
| `analysis.linearization` | `linearize` (and the `eps` default of the verbs in `EPS_DEFAULTS`) | A given `eps` means central differences; an omitted one gives the exact derivative where JAX traces (round 2, defect 3, pick (b)). |

## 3. Borrowed because the pick keeps today's code

Rounds 1 and 2 keep these as they are, so they are part of the integrated library, not debts:

| Module | Code lines | The pick |
| --- | ---: | --- |
| `core.signals` (the port model) | 180 | round 1 §4: both core reviewers keep today's port model |
| `dynamics.abstraction.mechanical`, `manipulator` | 244 | round 1 §4: the mechanical base, line for line |
| `core.trajectory` | 239 | a mathematical object (round 2, decision 11, B's middle) |
| `core.costs`, `sets`, `fields`, `distributions`, `shaping`, `geometry`, `kinematics`, `backends` | — | the mathematical objects (round 2, decision 11) |
| `core.params` | 510 | Used by the mathematical objects' descriptors (`own_params`, `held_params`, `param_view`). The integrated `System.params` is a plain attribute (round 2, 4a (a)). The shared part is held once by the compile (round 2, 4b), not by these descriptors. |
| `planning.evaluation` (`score_run`, `Evaluation`) | 274 | The judge's one scoring formula and its record. The trajectory-optimization prototype rewrote the record; the integrated judge keeps today's, unchanged. |
| `blocks.*` | — | round 2, decision 11: every standard block kept (`Step`, `WhiteNoise`, `TransferFunction`, …) |
| `dynamics.catalog.*`, `graphical.catalog.*` | 6,458 + 1,800 | stage A2: the plants need no new core |

## 4. Borrowed although a round-1 prototype covers it: the wiring layer

The wiring layer (wiring.py, operators.py, closed_loop.py, assembly.py, roles.py, topology.py) is
1,689 code lines. It covers `add_subsystem`, `connect`, `connect_new_output_port`, `expose`,
`autowire`, `+`, `>>`, `@`, `closed_loop`, `feedback`, and the roles.

Both core prototypes of round 1 wrote their own diagram:
- core A in about 300 lines;
- core B in about 320.

Neither carries the surface round 2 restores:
- `closed_loop`'s `Sum` insertion and its `True` edge inputs;
- `observer=` and `filter=`;
- `expose`, and `autowire` at the middle point;
- a nested box's boundary outputs with derived feedthrough;
- today's connection table, which the borrowed graphics (diagram drawing, `plot_trajectory`) read.

The integrated `DiagramSystem` therefore sits on today's `WiredDiagramMixin` and today's operator
functions. It replaces their evaluation: a diagram's `f`, `h`, an exposed output and a block's
input are all read off the one compile. The interpreted reference path is gone (round 2, core 2).

**Not yet done:**
- the merge-rule amendment (round 2, core 9i: merge on the controller side, the plant keeps
  `plant`);
- a rewrite of the layer to the prototypes' size.

**Who:** a later pass after C3. The layer's size is the largest single debt of this list.

## 5. Borrowed, for stage C2 (planners, trajectory optimization, control)

These run on the integrated core through the names below, or fail where they need today's
evaluator surface:

- `planning.*` except `evaluator`;
- `optimization.*`;
- `learning.*`;
- `control.*`;
- `estimation.*`;
- `analysis.*` except the patched `jacobian` and `linearize`;
- `interfaces.*`.

**Names kept only for borrowed importers:**
- in `core/linear.py`: `LTISystem` (= `StateSpaceSystem`), `DiscreteLTISystem`, `ConstantMatrices`,
  `LINEARIZATIONS`, `LINEAR_MODELS`, `design_point`, `point_component`, `require_arrays`;
- in `core/compiler.py`: `compile`, `compile_auto`, `compile_diagram`, `build_on_auto`;
- in `core/compile.py`: `Compiled.outputs`, `Compiled.compute_internal_signals_dict` (read by
  `analysis.linearization.point_outputs`);
- in `judge.py`: `controller_of`, `steps_of`, `EPISODE_LENGTH`, `paths_of`, `require_undrawn`.

**Known failures for C2:**
- `planning.trajectory_optimization.mpc.viz` imports `plant_run_of`, `samples_per_period` and
  `with_plant_steps` from the sampled diagram. This fails `pendulum_mpc_autotuning`,
  `racecar_dynamic_mpc`, `racecar_kinematic_mppi` and GRO860 `racecar_toward_mpc`.
- `planning.search.extenders` calls today's positional `rollout(x0, u_seq, t0, dt, params, …)`.
  This fails `pendulum_compare_planner`.

## 6. Borrowed, for stage C3 (graphics)

- `core.facades.plotting` and `core.facades.animation`: 581 code lines. They are kept as mixins on
  `System`, `DynamicSystem` and `StepSystem` until graphics' pick replaces them. The `game` verb is
  the integrated one.
- `core.facades.simulation`: 419 code lines. Only `scored_trajectory` (read by
  `compute_cost` and by plotting) is used.
- `core.inspect` (the text display): 189 code lines.
- `graphical.*`.
- `simulation.realtime.pygame_input`, `io` and `live_plot`: today's pilot protocol, `open(sys)`,
  `poll(t, x)` and `close()`, is the one the integrated live session reads. Its live plot is not
  ported (`plot=True` is refused).

## 7. Round-2 picks not built in the spine

- **Multi-rate loops** (round 2, core 3b). A loop with two clock periods is refused
  (`NotImplementedError`, checked in `test_spine.py`).
- **The per-tick host seam** (round 2, simulation 6, `next_from_signals(advance=)`).
- **`Simulator.last_debug`** (round 2, simulation 4).
- **`GeneralizedMechanicalSystem` as a child class** (round 2, core 10). Today's 115-line class
  is borrowed as is.
- **The merge-rule amendment** (§4).
- **One Gaussian policy** (round 2, rule 4) and **the step problem** (rule 5): stage C2's areas.
