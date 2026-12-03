<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Round 3, stage B1: re-verifying the numbers

**What this is:** an adversarial re-check of every number the clean-room review stated. I reran every round-1 requirement runner and every round-2 test script on today's `dev-alex`, including the examples changed by the demo clean-up and the style pass of 2026-12-03. I also recounted every line figure in both syntheses with one counter. The result is one ledger: `cleanroom/round3/verify-numbers/ledger.tsv`, with 114 rows. Each row gives the figure, where it is stated, today's value, how that value is known, and the difference. I fixed nothing in round 1's or round 2's files.

**How each number is marked:** *measured* means I ran it. *Recounted* means I counted it with the counter below. *Arithmetic* means it comes from other figures by a sum. *Estimate* means it was not measured. I wrote no library mathematics, so the textbook check against `dp.py` does not apply.

---

## 1. In plain words

- **The results hold.** On today's tree every result value matched:
  - all seven round-1 runners;
  - all 27 round-2 scripts, including round 2's value-iteration scripts;
  - check-2's MPPI seed sweep and Riccati check.

  Results that were byte-identical before are byte-identical now; nothing within tolerance moved outside it. Only wall times changed.
- **The six reviewed areas have not changed by a single line** since round 1: 38,558 code lines (recounted).
- **The library has.** It is 49,086 code lines today, not 50,401:
  - `experimental/` lost 1,271 lines in the 2026-12-03 sort (`engines/` and `symbolic/` deleted);
  - the catalog moved (plants +89, skins −134).

  Every "library" total in both syntheses is therefore **1,315 lines too high**. The part outside the six areas is 10,528, not 11,843.
- **Round 1's planners runner no longer runs on today's examples.** The style pass renamed `lap` to `traj_plant`, and the drone flagship became `drone_learns_to_fly_with_PPO.py`. A thin adapter that patches only those two names reproduces every number.
- **Some speed and size figures moved, and five verdict reasons should be restated:**
  - the frozen compiled form is about 15 % faster than the proposed device snapshot, not "the same";
  - the interpreted reference costs 1.6 to 1.7 times, not 2.3 times;
  - both core prototypes are further behind today's NumPy speed than round 2 measured;
  - the 4-D value-iteration extrapolation drops from about 35 minutes to about 20;
  - on the 2-D pendulum grid, today's JAX engine now solves faster than the prototype.

  None of these reverses a verdict. Each one changes the size of a reason.
- **Round 2's synthesis has two small inconsistencies in its own sums** (§3).

## 2. How it was checked

- **The counter:** check-1's `count.py`, copied unchanged. It reports two numbers:
  - code lines: lines that carry a token other than a comment or layout, minus docstring lines;
  - physical lines: `len(source.splitlines())`.

  `recount_lines.py` applies it to every line figure in both syntheses that names today's code or a prototype. A target is a file, a folder, or a definition by name.
- **The machine:** 4 cores, 15 GB. At most two jobs ran at a time. The timing repeats ran on a quiet machine.
- **Isolation:**
  - Runners that write into their own folder ran from a scratchpad copy (core A, control, trajectory optimization) or from a mirror tree (graphics and two round-2 graphics scripts), so round 1's and round 2's folders were not touched.
  - Runners that locate the examples from their own path (simulation, planners) ran in place, writing only to a scratch folder given by an environment variable.
- **The sources:** today's tree is `claude/cleanroom-run` at d46f43ed5, which contains `dev-alex` 133cefa2f. The examples changed after round 1 in fb463e126, b54db89ad and 479d94f0e. The library's six areas did not change.

## 3. Lines (all recounted, except where marked arithmetic)

| Figure | Stated | Today | Difference |
| --- | ---: | ---: | --- |
| Library, code lines | 50,401 | 49,086 | −1,315 |
| Library, physical lines; files | 84,663; 290 | 82,685; 284 | −1,978; −6 |
| The six areas | 38,558 | 38,558 | 0 (each area 0) |
| Outside the six areas | 11,843 | 10,528 | −1,315 |
| Catalog plants | 6,369 | 6,458 | +89 (`BouncingSpheres` in, boat trimmed) |
| Catalog skins | 1,934 | 1,800 | −134 (the boat's 3-D look out) |
| `experimental/` | 1,704 | 433 | −1,271; excluded from the wheel by `pyproject.toml` |
| Package `__init__` files and catalog index | 410 | 411 | +1 |
| `planning/spatial`, `interfaces`, `estimation` | 999, 221, 206 | the same | 0 |

**The library at each point, restated on today's tree** (arithmetic: round 2's six-area figures plus 10,528):

| Point | Stated | Today |
| --- | ---: | ---: |
| Hard cut | 20,500 – 21,560 | 19,192 – 20,242 |
| Middle | 26,130 – 26,690 | 24,813 – 25,373 |
| Light trim | 41,790 – 42,790 | 40,478 – 41,478 |

Round 1's points move by the same 1,315.

**Prototypes** (recounted, every one as stated):
- core A spine 882 (969 with its `adopt.py` harness);
- core B spine 838 (`system` 159, `diagram` 211, `compile` 284, `step` 127, `trajectory` 27, `linear` 30);
- simulation 416, trajectory optimization 771, planners 986, control 796, graphics 709.

**Named pieces of today's code** (recounted): every figure matches:
- compile 2,438, the facades 1,082, `params.py` 510, the linear classes 361, `GeneralizedMechanicalSystem` 115;
- `NativeSampledSystem` 72, the solver classes 338, the host clock runner 59;
- the planner's compiled face 244, `multiple_shooting` 110, the step problem 630, the rollout environment 254;
- `FigureSpec` and its renderers 825, the Plotly animation 633, the layered frames 237, `signals/` 629, the Meshcat pipelined window 48, `live_plot` 48;
- `IntegralImpedance` 62, `JointImpedance` 55, `poles` 15, `control/stochastic.py` 136, the sensitivity functions 139;
- the trajectory-optimization files 1,957.

Corrections:
- **`approximation.py`:** the 199 is physical. It is 101 code lines, so round 2's "−≈110" should read −101.
- **`LiveSearchPlot`:** the "132-line class" is physical; it is 59 code lines.
- **The math objects:** "≈2,138" is exactly 2,138, counting costs, sets, distributions, fields, shaping, kinematics and `geometry/`.
- **The value-iteration loop and JAX engines:** "≈660 physical" is 645. The JAX engine's "≈584 physical" is 583.
- **The trajectory-optimization report's 2,031** counts `initial_guess.py` twice. The 1,957 is right.
- **Round-2 prototype pieces, recounted:**
  - the canonical boundary is 13 lines (stated "ten");
  - the shared-part boundary is 26 (stated 30);
  - the finite-horizon extension is 23 (stated 24);
  - the static fold is 4 (stated 6);
  - the mechanical child class is 13, as stated.
- **The finite-horizon law today ("≈130 physical")** is spread across `dp.py` and `lookup_policy.py`, so it cannot be recounted as a unit.

**Arithmetic:**
- `totals.py` and `totals_r2.py` rerun to identical output.
- Two inconsistencies inside round 2's synthesis:
  - §1.3 says "about 830" for the low-end rise from decision 11, while its own §4 and `totals_r2.py` give 780 (230 blocks + 500 math objects + 50 adapters);
  - the hard cut's high end reads 21,550 in §1.3 and 21,560 in §4; the sum is 21,557.

## 4. The round-1 runners (all measured)

| Runner | Today |
| --- | --- |
| Core A | 33 of 34 rows identical; the wall-time row differs |
| Core B | 21 of 21 pass, the same rows as check-1 (racecar wall time: today 10.3 s, prototype 17.5 s) |
| Simulation | the comparison section is identical text, timings dropped; the offroad game still differs by 0.263 relative, the cart-pole game by 3.57·10⁻⁵ |
| Trajectory optimization | every row of the four JSONs is identical; tracked plan 38.020677 against 38.020735; racecar MPC state cost 181.708 against 152.105, with 80 infeasible solves |
| Control | 55 rows identical; the largest relative error, 1.24 %, is the sampled region-of-attraction level the synthesis names |
| Graphics | five JSONs identical; Meshcat 98.0 against 11.2 commands and 20.03 against 2.17 kB a frame |
| Planners, as committed | **fails** on `racecar_kinematic_mppi` (`KeyError: 'lap'`) and `drone_learns_to_fly` (file not found) |
| Planners, adapted | the seven other cases are identical to check-2's rerun: 288 of 40,401 edge nodes, 14 on the approximation notebook; RRT's 5.4 against 50.1 |

The drone case now runs through the adapter, but its "prototype" side equals today's: the RL planner was never prototyped, so nothing gets swapped in. `pendulum_mpc_autotuning`, a hard requirement since fb463e126, is covered by no round-1 runner.

## 5. The round-2 tests (all measured)

**Every printed value is identical.** That covers:
- traces per call;
- the 400 interpreted calls;
- jaxnet's sampled loop to 2.146·10⁻¹⁴;
- the shared-part defects (ẍ = −3, `grad` −1/−1);
- 6.48·10⁻¹⁶ and 2,000 extra signal passes;
- 6.1316 rad;
- 1.9·10⁻¹⁵;
- the child class on five bodies;
- the lost `plant` role;
- the host seam gap of 0.0;
- the plane at 0.40 m against 20.01 m;
- 16.6826 against 27.9326;
- 8.31·10⁻⁷;
- 276 poles and the `LinAlgError`;
- 31.3 past the horizon;
- K = [30, 96];
- 1,111 commands;
- 41 against 46 nodes;
- the finite-horizon 0.4639 / 0.5801 / 0.4312 and 4.547·10⁻¹³;
- every value-iteration checksum.

`usage2.py` differs only by two line numbers the style pass moved.

**Timings that moved enough to restate a reason:**

| Claim | Round 2 | Today | Verdict |
| --- | --- | --- | --- |
| The frozen form buys nothing | 18.8 µs both | frozen 10.4–11.6 µs; device snapshot 12.1–14.0 µs (4 runs, each a median of 7 × 2,000 calls) | about 2 µs (15 %) faster on every run: small, but not nothing |
| The interpreted reference costs NumPy | 2.3× | 1.60–1.70× (4 runs) | the drop holds; restate the cost |
| NumPy speed of the cores (budget: today's) | A 1.25×, B 1.74× slower | A 1.34–1.49×, B 1.77–2.04× slower (`lqr @ CartPole`) | neither prototype meets the budget |
| Meshcat on jaxnet's rig (unpipelined / today / pipelined / general packer) | 131 / 66 / 54 / 48 ms | 92 / 33 / 30 / 30 ms (3 quiet runs) | order holds; the general packer ties hand packing, so dropping the hand packing stands |
| Value iteration, 2-D: prototype against today's JAX engine | 2.7–3.1 against 3.06 s | 2.28 against 1.81 s; against NumPy 5.5–5.9× faster | "5 to 6 times faster" holds against NumPy only |
| 4-D cart-pole, the prototype | 361 s build, 2.75 GB, "about 35 min and about 14 GB" at 2.5 M nodes | 199 s, 2.75 GB; JAX 5.5 + 11.1 s, 6.44 GB | the same linear extrapolation gives about 20 min and about 16 GB (estimate); the memory reason holds, the time reason weakens |
| k-d tree against brute force | 67.6 against 25.6 s | 36.8 against 15.2 s (2.4×) | holds |
| Plotly against matplotlib live plot | 140 against 1.3 ms | 99.7 against 0.89 ms | holds (112×) |
| A constant input: one solve | 2.60 → 0.01 s; 48 → 0.04 s | 1.79 → 0.01 s; 31.2 → 0.03 s | holds |

## 6. The synthesis-level claims (measured)

- **Swing-up at the default `maxiter`:**
  - stops at 100 iterations, with defect 0.0016 and `success` false;
  - at 500 it converges in 179 iterations (J 9.97349).
  - The run at 100 went first and paid the JAX compile, so the "about 2 s" cost of 500 is not measured cleanly here.
- **The open-loop plan's score:** 41.2213 at `dt` None and 0.2; 42.1973 at 0.05; 42.2003 at 0.01 and 0.002.
- **`linearize(eps=0.01)` under JAX:** 2.67·10⁻⁵ relative from central differences.
- **The Riccati sweep:** `K(0)` is 1.204 from the converged gain with the left sample and 0.234 with the mean of the interval's ends.
- **MPPI clearance:** the 14 seeded runs are identical to check-2's. The prototype is below today's lowest (0.083 m) on seeds 3 and 4 (0.054 m and 0.028 m). Mean 0.1455 m against 0.178 m.
- **MPPI's `control_cost` read as a weight** (α = 0):
  - the prototype runs 10.098 m, the recorded figure to the digit;
  - today's planner runs 10.14 m and leaves the corridor (least margin −0.013 m).

  The figure describes the weight-one reading, not the prototype.
- **The layered matplotlib frames:** the notebook player is 2.96× and 2.89× faster, the GIF 1.59× and 1.88× (median of 3, warm). Check-2's "3.0 to 3.5" should read about 3.

## 7. For the stages after me

1. **Restate every library total minus 1,315** (§3), and decide whether `experimental/` counts at all: it is outside the wheel.
2. **Round 1's planners runner needs `planners_adapted.py`** on today's examples. Any stage that reruns it, or check-2's MPPI sweep, should use the adapter or the copy `mppi_seeds_adapted.py`.
3. **Five reasons to restate in FINAL.md:**
   - the frozen form's cost (about 15 %);
   - the reference's cost (1.6×);
   - the cores' NumPy gap (1.3–2.0×);
   - the 4-D time extrapolation (about 20 min);
   - value iteration's speed claim, which holds against NumPy, not against today's JAX engine.
4. **Stage D (speed) should treat the cores' NumPy speed as an open finding.** Neither prototype meets round 2's own budget.
5. **Round 2's synthesis:** 830 should be 780, and its hard-cut high end should be one figure.

## 8. Not verified

- **Every ≈ figure of the middle and light-trim points.** They are estimates; only their arithmetic was checked.
- **check-1's offroad comparison against an RK4 reference** (2.6·10⁻¹³; no stored script).
- **The UR5's 13 ms frame.**
- **Meshcat's 30 % page-reuse saving.**
- **The tutorials.** No round-1 runner or round-2 script runs them.
- **Speed on any machine but this one.**

## 9. Files

All under `cleanroom/round3/verify-numbers/`:

| File | What it holds |
| --- | --- |
| `ledger.tsv` | the 114-row ledger |
| `count.py` | check-1's counter, unchanged |
| `recount_lines.py`, `recount_lines.txt` | the line recount |
| `run_round2.sh` | reruns every round-2 script |
| `planners_adapted.py` | round 1's planners runner on today's renamed examples |
| `mppi_seeds_adapted.py` | check-2's MPPI seed sweep through the adapter |
| `mppi_weight.py` | the weight-one reading of `control_cost` |
| `verify_claims.py` | the swing-up and open-loop scoring figures |
| `reruns/` | every output: `round2/<batch>/`, the round-1 JSONs, `timing-repeats.txt` |
| `JOURNAL.md` | the run's journal |

