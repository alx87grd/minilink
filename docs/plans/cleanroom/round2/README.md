# The clean-room review, round 2: the reports

The second round of the clean-room review, run from the plan in
[../../cleanroom-round2.md](../../cleanroom-round2.md). For each of round 1's 74 proposals it
read the feature's history (commits, deleted plan docs, rulings, the tests added with it), its
use beyond the hard requirements (tutorials, teaching, workbench, jaxnet, the class notes, the
maintainer's website, pyro), classified its reason as accretion or real, and tested the old
case on the new design. No decision is recorded here.

| Report | What it holds |
| --- | --- |
| [SYNTHESIS.md](SYNTHESIS.md) | **Start here.** 32 confirmed, 37 amended, 5 rejected; the about 45 real reasons round 1 missed, by family; the revised lines (the middle at about 26,100 to 26,700 code lines); the decisions as they now stand, in order |
| [core-1.md](core-1.md) | The core's architecture: one compiled evaluator, the interpreted reference, the sampled loop, parameters, the running cost |
| [core-2.md](core-2.md) | The core: linear systems, facades, ports, operators, `GeneralizedMechanicalSystem`, blocks and math objects |
| [rules-sim.md](rules-sim.md) | The rules that cut across areas, and simulation |
| [trajopt.md](trajopt.md) | The planning problem and trajectory optimization |
| [planners.md](planners.md) | Dynamic programming, search, MPPI, MPC, learning, the LQR planner |
| [control.md](control.md) | Control and analysis |
| [graphics.md](graphics.md) | Graphics |

The test scripts and their outputs, and each batch's journal, stay on the branch
[`claude/cleanroom-run`](https://github.com/alx87grd/minilink/tree/claude/cleanroom-run/cleanroom/round2),
which is never merged; links in these reports to those files point there. The core-1 batch ran
before pyro was added to the context; the six batches after it read pyro.
