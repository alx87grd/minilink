# Minilink's pipelines, in pictures

The library map, in one palette: blue, the three foundations and where a `System` comes
from; a colour per tool, cool for the tools that start from the system and warm for those
that start from the problem; indigo, JAX. `p` is one object's own parameters, the `p` of
`f(x, u, t; p)`. The figure is drawn by `docs/pipeline_figures.py` (`python
docs/pipeline_figures.py` rebuilds `docs/_static/pipeline_map.svg`; `python
docs/make_assets.py map` the README's PNG too).

## The library on one page

A `System` is made one of three ways: a composition of blocks (`ctl @ plant`, `a >> b`, a
`DiagramSystem`), a class of your own that writes `f` (and `h`, `tf`), or a model from the
catalog: a plant (`Pendulum()`), or a robot arm built from its description (`load_urdf(file)`,
or `dh_manipulator` on a Denavit-Hartenberg table). The tools cannot tell them apart.

Three foundations (CONSTITUTION §1.1) hold the library: the model, a `System`; the task, a
`PlanningProblem` built on it; and the solver boundary, a `MathematicalProgram` and its
`Optimizer`. Every tool is a path from them: simulate, play, analyze, identify and design
straight from the system; plan, learn and evaluate from the problem. Each tool's card holds its
equation and a picture of what it gives back.

- **Simulate** returns a trajectory.
- **Play** is the live session (`sys.game()`), keyboard or joystick on the wall clock; a
  simulated trajectory replays as the same animation (`sys.animate(traj)`).
- **Identify** (`identify(sys, trajectories, wrt)`) fits the parameters of the system to
  recorded trajectories by least squares and returns the system with the fitted values.
- **Learn** fits a policy from interaction (PPO, SAC) or from an expert's demonstrations
  (imitation).

The dashed arrows are the paths that solve a program: identification, trajectory optimization
and tuning. The blue line is the way back: a controller closed on the plant with `@`, or a
fitted model, is a `System` again, open to every tool. The JAX strip says what equations that
trace under JAX give: the tools built on them compile once (`jit`), give exact gradients
(`grad`), and simulate many cases in one call (`vmap`).

![The library on one page](_static/pipeline_map.svg)
