# The clean-room review run

The working folder of the overnight clean-room review. [PLAN.md](PLAN.md) is the plan the
maintainer approved; it is the brief every agent of the run follows.

One folder per agent, written by that agent only:

| Folder | Agent |
| --- | --- |
| `requirements/` | the two requirements inventories (`examples-tutorials.*`, `courses.*`) and `context.md` |
| `core-a/`, `core-b/` | the two independent core reviewers |
| `simulation/` | simulation |
| `trajopt/` | the planning problem, trajectory optimization and the optimizer |
| `planners/` | dynamic programming, search, MPC and MPPI, learning |
| `control/` | control and analysis |
| `graphics/` | graphics |
| `check-1/`, `check-2/` | the two adversarial checks |
| `SYNTHESIS.md` | the synthesis draft |

Each area folder holds `JOURNAL.md`, `design.md`, `prototype/`, `run_requirements.py` and
`report.md`. This branch is never merged: the reports move to `docs/plans/` on `dev-alex` on the
maintainer's go, the prototypes stay here.
