# The clean-room review: the reports

The reports of the overnight clean-room review, run from the plan in
[../cleanroom-run.md](../cleanroom-run.md). Each area was designed from scratch against the
requirements (the examples and the course-list notebooks), proved by a prototype on its hardest
scripts, and only then compared with the code. No decision is recorded here.

| Report | What it holds |
| --- | --- |
| [SYNTHESIS.md](SYNTHESIS.md) | **Start here.** The library's size today and at each point (hard cut, middle, light trim), the proposed shape per area, where the two core reviewers differ, the decisions in the order to take them, what the checks refuted |
| [core-a.md](core-a.md), [core-b.md](core-b.md) | Core modelling and compile, two independent reviewers |
| [simulation.md](simulation.md) | Simulation |
| [trajopt.md](trajopt.md) | The planning problem, the judge, trajectory optimization and the optimizer |
| [planners.md](planners.md) | Dynamic programming, the LQR planner, search, MPPI, MPC, learning |
| [control.md](control.md) | Control and analysis |
| [graphics.md](graphics.md) | Graphics |
| [check-1.md](check-1.md), [check-2.md](check-2.md) | The adversarial checks: every number re-run, lines recounted, each drop searched for what it breaks |
| [round2/](round2/README.md) | The second round: each proposal's history and wider use, the reasons round 1 missed, the revised verdicts and lines |
| [context.md](context.md) | The facts the reviewers read: the courses as a syllabus, the teaching repository, workbench, the roadmap's direction |

**Where the rest is.** The prototypes, each area's `design.md` (written before the area's code
was read), `run_requirements.py` (the prototype against today's code), the journals and the full
requirements inventories stay on the branch
[`claude/cleanroom-run`](https://github.com/alx87grd/minilink/tree/claude/cleanroom-run/cleanroom),
which is never merged. Links in these reports to those files point there.

**How the reports were saved.** The harness refuses report files written by subagents, so most
reports were returned in each agent's result and saved by the orchestrating session unchanged.
Core reviewer B wrote its own file through the shell after the refusal; check-1 records it.
