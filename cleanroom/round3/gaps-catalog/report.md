<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Round 3, stage A2: the catalog plants and skins

**What it is:** this report covers the code that rounds 1 and 2 held constant: the catalog plants (`minilink/dynamics/catalog/`) and the catalog skins (`minilink/graphical/catalog/`). It asks:
- which plants and skins the courses, the class notes, the research and the roadmap need;
- whether each plant's page reads like the textbook (RULES §5, `dp.py`);
- whether each skin can be drawn with the seven shapes graphics proposes;
- where each family came from;
- a spectrum with lines, and a verdict per family.

**Where it sits:** round 3, stage A (cover the gaps), second of two agents. Nothing in the library changed.

**How each number is known:** measured (I ran it, with the script named), recounted (counted again by another method), or estimate.

All scripts, outputs and the prototype are in `cleanroom/round3/gaps-catalog/` on `claude/cleanroom-run`.

I wrote no library mathematics. The prototype's drawing code is not an equation path, so the textbook check beside `dp.py` does not apply to it. I did read the plant pages beside `dp.py` for the audit (§3).

---

## 1. In plain words

**How big it is (measured, check-1's code-line counter):**
- 6,458 lines of plants in 35 files, and 1,800 lines of skins in 6 files: 8,258 in all.
- 51 plants are on `minilink.catalog` and on the root prelude. TODO counts 50; `BouncingSpheres` came in on 2026-12-03.
- Round 1's 6,369 and 1,934 predate that day's demo clean-up.

**Who needs it.** The examples and the 19 course notebooks name 13 plants and 4 drawing helpers. Those pull in their bases: the whole car ladder (kinematic, dynamic and drivetrain bicycles, the 3-D car), the tire and terrain modules, and most of the skins. So the hard set already keeps **4,393 of 8,258 lines** (measured).

**A third course gate that round 1 left out.** Round 1's hard set covers two course lists (GRO501, GRO860). ROADMAP §4.3 is the GMC714 checklist: the robotics course's labs, which still run on pyro and move to minilink in its winter term. It names:
- `KinematicBicycle`, `TwoLinkManipulator`, `ThreeLinkManipulator`, `UR5Manipulator`;
- `LongitudinalTorqueCar`, `DynamicBicycle`;
- `Pendulum`, `CartPole`.

GRO501's checklist (§4.2) also names `LongitudinalTorqueCar`.

The catalog clean-up in TODO decides which plants stay supported by a rule ruled on 2026-11-07: a plant stays if a kept demo, a course notebook or the tutorial uses it. As written, that rule would move `TwoLinkManipulator`, `ThreeLinkManipulator` and `LongitudinalTorqueCar` to the experimental tier, against §4.3's gate. The rule needs the course gates added, or the maintainer's word that the GMC714 labs count as course notebooks.

**The pages read well; most of each page is not the equations.**
- 78 % of the 288 equation paths pass every mechanical check of RULES §5 (measured).
- The ones I read by hand follow the six blocks of RULES 5.3, with equation comments where the code cannot write the textbook form: `Pendulum`, `CartPole`, `SuspensionCar3D.f`, `ThreeBody.f`, the tire laws.
- But only 39 % of a page's lines are equations. The rest:
  - constructors with ports and labels: 1,599 lines;
  - drawing (`tf` and the geometry hooks): 1,221;
  - the cars' sensor ports: 333;
  - solver hints: 126.

**The skins fit the seven shapes.**
- 57 looks (every plant with its own drawing, plus the skins the examples set) hold 775 drawing objects of 11 classes (measured).
- Every one converts onto round 1's seven shapes, using round 1's bridge with round 2's amendment (a `Rod` becomes a `Cylinder`), and keeps its extent.
- No catalog look uses the two time-indexed polylines.
- Two of round 1's helpers draw differently from today:
  - `arrow` draws barbs half as wide (0.22 m difference on the cart-pole's force);
  - `torque_arc` draws no chevron, which touches 16 torque glyphs.

  Both need fixing before stage C.

**Twins.** Ten subclass cases equal their parent exactly, with max |Δf| = max |Δh| = 0 on 200 seeded points each (measured):
- with one number changed: the three floating mass chains (`k1 = 0`), the kinematic racecar on the bicycle's numbers, the boat with a current at zero current;
- with one input channel at zero: `Acrobot`, `UnderactuatedRotatingCartPole`, `Drone2DWithSideThruster`;
- with the noise ports at zero: `NoisyPendulum`, `NoisyCartPole`.

**Recommendation: the middle.**
- Keep every plant that a script, a course gate or the research uses: 36 plant classes and the skins they draw with. That is **6,240 lines of today's code (measured)**, about **5,800 to 6,000 lines** after the trims inside the kept pages (estimate).
- It breaks nothing outside the tests and the benchmarks.
- What leaves is 15 plants that only their tests run, or that only the class notes draw. `BouncingSpheres` moves to the benchmarks.

---

## 2. Who needs which plant

The source is `usage.py` / `usage.txt`: every top-level class and function of both folders, counted per tier, notebook code cells only. Sources were read on their newest branches:
- teaching on `origin/dev-alex` (e5dbe80);
- workbench on `dev-alex`;
- jaxnet on `dev`.

**The evidence beyond the hard set:**
- **jaxnet** imports neither catalog (measured: grep of `dynamics.catalog|minilink.catalog|graphical.catalog` on `dev`). It builds its own blocks on `GeneralizedMechanicalSystem`, which stays because the boat uses it too.
- **workbench** (research):
  - the dynamic supervisor imports `DrivetrainBicycle`, `Terrain`, `BrushTire`, `GRIP_FLOOR` and `offroad_car_skin_3d`, and its estimator reads the car's `imu`, `wheels`, `velocity`, `delta` and `slips` ports;
  - the friction prototypes import `UdeSRacecarDyn` and `racecar_skin_3d`.
- **The class notes** (`notes_keywords.sh` / `.txt` counts files per physical system):
  - **Robotics notes:** the vehicle-modelling chapter's wheel-model table (`tab:wheel_fidelity`) is the catalog's car ladder, rung for rung (`HolonomicMobileRobot`, `KinematicBicycle`, `DynamicBicycle`, `SuspensionCar3D`). The tire section is the catalog's tire laws. The chapter also draws a 1-DoF quarter car, a planar drone, a 3-DoF plane in the vertical plane ("en construction") and a low-speed boat.
  - **GRO860 notes:** the pendulum, the inverted pendulum, the cart-pole, the planar drone and the double integrator. The double pendulum appears only as a dimensionality example.
  - **GRO501 guide:** the racecar problem-based project (a longitudinal model, then the bicycle) and Dorf P2.46. P2.46 is a two-mass quarter car written by hand as an `LTISystem`, not the catalog's `QuarterCar`.
- **The maintainer's website** builds its figures from `Pendulum`, `InvertedPendulum`, `CartPole`, `DoubleIntegrator`, `Drone2D`, `UdeSRacecar` and `SingleMass`.

**Per family:**

| Family | Today | Hard set and tutorial | Course gates, research, teaching | Notes only | Tests only |
| --- | ---: | --- | --- | --- | --- |
| Pendulums and cart-poles | 819 | `Pendulum` (10 hard files), `InvertedPendulum`, `CartPole`, `NoisyCartPole`; tutorial `NoisyPendulum` | — | — | `DoublePendulum`, `Acrobot` (also 2 benchmarks), `RotatingCartPole`, `UnderactuatedRotatingCartPole`, `TwoIndependentPendulums` |
| Mass-spring-damper | 319 | `SingleMass` (GRO501 `numpy_linear_systems`) | — | — | `TwoMass`, `ThreeMass`, the three `Floating…` |
| Equation level | 150 | `DoubleIntegrator` (two GRO860 notebooks) | `Lorenz` (teaching) | — | `TripleIntegrator`, `VanDerPol` |
| Three bodies | 157 | — | `ThreeBody` (teaching) | — | — |
| Contact | 86 | — | — | — | `BouncingSpheres`, plus the simulation benchmarks |
| Manipulators | 1,085 | `UR5Manipulator` (example, game) | GMC714 gate `TwoLink`, `ThreeLink`; teaching `FiveLink`, `KinematicManipulator` (§4.3's "task-space position control with a nullspace posture") | — | `OneLinkManipulator` |
| Aerial | 952 | `Drone2D` (GRO860 PPO), tutorial `Rocket` | — | `Plane2D` (robotics notes, chapter in construction) | `Plane3D`, `Drone2DWithSideThruster`, `SpeedControlledDrone2D`, `ConstantSpeedHelicopterTunnel` |
| Marine | 242 | — | `Boat2DWithCurrent` (3 teaching boat-parking scripts) | `Boat2D` (robotics notes; base of the current boat) | — |
| Vehicles | 2,648 | `UdeSRacecar`, `UdeSRacecarDyn`, `OffRoadCar3D`, `Terrain`, `Bumps`, and their bases; tutorial `BicycleDynRate` | GMC714 `LongitudinalTorqueCar`, `DynamicBicycle`, `KinematicBicycle`; research `DrivetrainBicycle`, `BrushTire`; teaching `FormulaCar3D`, `HolonomicMobileRobot` | `QuarterCar` (a figure in the robotics notes) | `MountainCar`, `Slope`, `TerrainBlock`, `MagicFormulaTire`, `LinearTire` |

Skins (1,800 lines):
- **hard:**
  - `racecar_skin_3d` (4 hard files), `racecar_skin_2d` (GRO501 `racecar_lqr_to_mpc`);
  - `ur5_skin` and `offroad_car_skin_3d`, through their plants;
  - `car_skin_2d`, the kinematic bicycle's default;
  - the helpers `spring_between` and `point_pose`, which two course notebooks import.
- **teaching:** `formula_car_skin_3d`, through `FormulaCar3D`.
- **tests only:** `plane_skin_3d` with `plane_airframe_3d`, and `car_skin_3d` (also workbench's frozen log).
- `boat_skin_2d` is 6 lines.

---

## 3. Each plant's page against the textbook form

**The mechanical audit** (`audit_textbook.py` / `.txt`, measured):
- It reads every method of a plant class that takes `params`, and every module function that computes with `xp`; the drawing hooks are left out.
- 288 equation paths; **226 (78 %) break none** of these rules:
  - the `params` and `xp` bindings (RULES 5.2, 5.3);
  - no field read with `self.` in a math line (5.3);
  - no equation or array on the `return` line (5.3);
  - no type hint in the signature (5.1);
  - no `np.` call (5.17);
  - no Python `if` on a value (5.15).
- The faults, by place:
  - **Manipulators** (`arms.py` 9, `ur5.py` 9). The UR5's recursive Newton-Euler and articulated-body algorithms read `self.dof` and branch on `gravity`. `KinematicManipulator` delegates to a hidden `_kin_arm` set from outside `__init__`, with `hasattr` probes (TODO's textbook-pass row T3 names it).
  - **The car rungs.** The tire-part plumbing (`lent_tire_params`, `part_tire_stiffnesses`) and the sensor methods read `self.` fields.
  - **The mass-spring-damper chains** build `C` and `D` with `np.`, so they do not trace (T3 names it; confirmed).
  - **The other `if` faults** are mostly structural switches read at build time (`if wheel_angles:` on the 3-D car), or `ThreeBody`'s `if i == j: continue` on an index, which traces. They are not defects.
- A call to a hook of the same model (`H = self.H(q, params)`, the textbook's `H(q)`) is reported apart (92 places) and is not a fault.

**Read by hand, beside `dp.py`:**
- `Pendulum` (82 lines) and `CartPole` (173) are the reference form: the six blocks, the equation comment where the code solves for a term (`(m l²) ω̇ = …`), one parameter per line.
- `SuspensionCar3D.f` (86 lines) is long, but it is the textbook derivation in order:
  - corners, resultant force, translation in the heading frame;
  - rotation in the body frame, the Euler-rate map;
  - kinematics, drive, servo;
  - each block opened by its equation.
- `ThreeBody.f` writes the sum `Σ_{j≠i}` as two loops. That is readable and traces.

**What a page is made of** (`page_anatomy.py` / `.txt`, measured; roles split by method name):

| Family | Equations | Build | Outputs | Hints | Drawing | Module | Equation share |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Pendulums | 259 | 170 | 0 | 36 | 265 | 89 | 32 % |
| Manipulators | 637 | 223 | 0 | 0 | 171 | 54 | 59 % |
| Aerial | 392 | 190 | 0 | 0 | 256 | 114 | 41 % |
| Vehicles | 913 | 771 | 333 | 90 | 285 | 256 | 34 % |
| All | 2,527 | 1,599 | 333 | 126 | 1,221 | 652 | 39 % |

**What this says:**
- The equations already read like the textbook.
- What dilutes a page is, in order:
  1. the constructor's port and label set-up (72 lines only copy the state's labels or units onto an output: recounted, against TODO's 56);
  2. the drawing (697 lines of geometry hooks and 194 of helpers on the plant pages, beside the 1,800 of skins);
  3. on the cars, the sensor ports. `DynamicBicycle` and `DrivetrainBicycle` each carry near-copies of `slips`, `grip`, `imu` and `ltr`: 11 of 15, 17 of 21, 16 of 20 and 15 of 16 lines identical (measured). They differ only in where the steer and the wheel input come from, which the base's `wheel_rate_and_steer` hook already answers.

---

## 4. The skins against the seven shapes

`test_shapes.py` (measured):

| Class today | Objects | Shape |
| --- | ---: | --- |
| `TriangleMesh` | 162 | `Mesh` |
| `Sphere` | 156 | `Sphere` |
| `Rod` | 148 | `Cylinder` along −y (round 2's `Rod` helper) |
| `CustomLine` | 98 | `Line` |
| `Arrow` | 63 | `Line`, from the `arrow` helper |
| `Box` | 57 | `Box` |
| `Circle` | 52 | `Circle` |
| `TorqueArrow` | 16 | `Line`, from the `torque_arc` helper |
| `Point` | 11 | `Point` |
| `ExtrudedPolygon` | 7 | `Mesh` (round 2's `ExtrudedPolygon` helper) |
| `Plane` | 5 | `Mesh`, a quad the camera does not fit |

- All 775 objects of the 57 looks convert, with 0 failures, and each keeps its extent.
- Graphics' seven shapes with round 2's helper names cover the whole catalog.
- `VanDerPol` and `Lorenz` draw nothing.

**The prototype** (`prototype/pendulum_looks.py`, tested by `test_pendulum_looks.py`, measured):
- It writes the pendulum's and the cart-pole's looks directly on the seven shapes, as skin functions outside the plant pages.
- Against today's drawing converted by the bridge, on 50 seeded states:
  - every body shape is identical (max |Δ| = 0);
  - the torque arc differs by 2.8·10⁻¹⁷;
  - the force arrow differs by 0.222, because round 1's `arrow` draws its barbs at ±0.5 of today's width.
- Lines:
  - the looks take **43 lines at 88 columns, against today's 98** on the two pages;
  - plus 21 lines of helpers that belong to graphics: `rod`; `ground_line`; and `torque_arc` with its chevron, which round 1's helper lacks;
  - the saving is mostly layout (today's keyword-per-line constructor calls), not design.

---

## 5. Where each family came from

From the first commit of each file and `git log -S` of each class.

- **The pyro import of 2026-05-31** (604590c50, "started to review pyro imported catalog") brought most plants with their pyro names:
  - the drones, rocket, plane, boat, mass-spring-damper chains, integrators, Van der Pol;
  - the planar arms, mountain car, the propulsion and steering cars, the quarter car.

  pyro had them all, plus the `…withObstacles` variants, which `planning/spatial` replaced. The port table (`pyro-port-remaining.md`) still lists their pyro demos as partial.
- **Pendulum pages:** minilink's own since 2026-04-24, then aligned with pyro.
- **minilink's own additions:**
  - `UR5Manipulator` (2026-07-25);
  - `ThreeBody`, `Lorenz`, `Plane3D` (2026-07-27; `Plane3D`'s commit says "testing a 3D plane to validate");
  - `BicycleDynRate` (2026-07-18, "testing new modeling ladder");
  - the UdeS racecar (2026-09-20);
  - the short names `NoisyPendulum`, `NoisyCartPole`, `KinematicManipulator` (2026-10-23);
  - the 3-D car with its presets, the tire module's four laws, the terrain module and `DrivetrainBicycle` (all 2026-11-11, the car part of the catalog clean-up);
  - `BouncingSpheres` (2026-12-03, distilled from the deleted contact engine; its only non-test users are two simulation benchmarks).
- **Skins:**
  - `skins.py` and `shapes.py` moved out of `dynamics/catalog/_graphics.py` on 2026-06-29;
  - `racecar_skin.py` came with the racecar (2026-09-20);
  - `car_skins_3d.py` came on 2026-11-11, repainted three times that day;
  - the boat's 3-D lofted hull, added 2026-10-14, was cut to 6 lines on 2026-12-03.
- **Rulings already on the catalog:**
  - the catalog clean-up (K8, TODO §2): two import layers; support by test; the unsupported plants to the experimental tier by the 2026-11-07 rule; twins merged; "no two supported plants differ by parameters alone", except the UdeS racecar's preset classes, ruled 2026-11-11;
  - the catalog-hygiene row (S64): parameter keys, one port layout across the bicycle rungs, the copied labels;
  - the mechanical-hierarchy review (S32): the boat and the plane as children of `MechanicalSystem`;
  - the general serial chain (C6);
  - the textbook-pass catalog row (T3).

---

## 6. From scratch

A catalog is a set of textbook models. Each earns its place by a lesson, a course lab or a research use, never because it was ported. **The page holds the model and nothing else:**
- the equations;
- the frames `tf`, which are equations of where the bodies are;
- the parameters, with the ports and their labels and units.

**What changes against today:**
- **The look** moves to a skin function beside the others in `graphical/catalog`, as the UR5 and the cars already do. One mechanism, the `skin` attribute, then replaces two (geometry hooks overridden on the page, and skins).
  - The prototype shows the look and the force glyphs as two plain functions on the seven shapes.
  - It also removes the import of `minilink.graphical` from 21 of 25 plant modules (measured). That import loads no matplotlib, so this is a readability and modularity point, not a speed one.
  - **Decision for the maintainer:** CONSTITUTION §2 allows shapes as declarative data on a system. Moving them off the page is a choice, not a fix.
- **A port that copies the state** reads its labels from the state (S64), so the 72 copy lines go.
- **The car rungs** share one sensor layout on the base, through the hook the base already has.
- **One class per model a student learns.**
  - A variant that is the same model at another number is a parameter: the floating chains are the grounded chains at `k1 = 0` (measured equal), and the boat with a current is the boat with a current of zero.
  - A variant with another input or a noise port (`Acrobot`, `NoisyPendulum`) is a different block diagram, and a student meets it as its own name. Those stay as classes where a user needs them.

**What stays as today, and why:**
- **The car ladder:** it is the robotics notes' table rung for rung, the GMC714 labs' weeks 1 and 6, GRO501's project vehicle, and the research's car.
- **The hand-written arm pages** (`TwoLinkManipulator`, `ThreeLinkManipulator`): GMC714 weeks 2 and 3 derive `M`, `C`, `g` "mostly by hand", so the page is the lab's answer key. The general serial chain (C6) should sit beside them, not replace them.
- **The UR5's recursive Newton-Euler and articulated-body algorithms:** the arm is too large to write by hand. They are textbook algorithms written as such; their field reads are the remaining work.

---

## 7. The spectrum

Each figure below is lines of today's code kept at that point (measured, `spectrum.py` / `.txt`), with the trims inside the kept pages estimated. The trims:
- the drawing on the shapes saves 25 to 55 % of the kept hook lines; the upper end is the measured pendulum pages, the lower end a guess for denser pages;
- the copied labels go (counted per point);
- the floating chains and the current boat merge: about 20 lines;
- the duplicated car sensor methods go: about 60 to 75 lines.

The skins are held at today's size at every point (estimate: the bridge maps them one to one, and no skin was rewritten).

| Point | What it keeps | Today's code kept (measured) | After the trims (estimate) | What it breaks |
| --- | --- | ---: | ---: | --- |
| Today | 51 plants and every skin | 8,258 | — | — |
| Light trim | Every plant; twins merged; drawing on the shapes; copies gone | 8,258 | ≈ 7,600 – 7,900 | nothing |
| **Middle (recommended)** | Every plant a script, a course gate or the research uses (36 classes) | **6,240** | **≈ 5,800 – 6,000** | the tests and catalog-registry rows of 15 plants; `BouncingSpheres` moves to `benchmarks/` |
| Middle, with what only the notes draw | + `QuarterCar`, `Plane2D` | 6,697 | ≈ 6,200 – 6,450 | as the middle |
| Hard cut | The examples' and course notebooks' plants with their bases | 4,393 | ≈ 4,150 – 4,250 | 3 tutorials (`03_mpc_and_mppi`, `05_problem`, `showcase_minilink`); 16 teaching scripts; GMC714's gate (`TwoLink`, `ThreeLink`, `LongitudinalTorqueCar`) |

Intermediate tiers (measured):
- with the tutorials: 4,730; this still breaks 13 teaching scripts and the gate;
- with the course gates: 5,339; this still breaks 10 teaching scripts;
- research adds nothing beyond the gates: its plants are already bases of the hard set.

**Per family at the middle, today's code kept** (measured; the two package `__init__` files apart, 45 lines):

| Family | Today | Middle | Hard |
| --- | ---: | ---: | ---: |
| Vehicles | 2,648 | 2,314 | 1,897 |
| Skins | 1,755 | 1,604 | 1,369 |
| Manipulators | 1,085 | 999 | 394 |
| Aerial | 952 | 269 | 142 |
| Pendulums | 819 | 406 | 380 |
| Mass-spring-damper | 319 | 110 | 110 |
| Marine | 242 | 242 | 0 |
| Three bodies | 157 | 157 | 0 |
| Equation level | 150 | 94 | 56 |
| Contact | 86 | 0 (to the benchmarks) | 0 |

**Scores, 1 to 5** (my judgement):

| Point | Simplicity | Readability | Modularity | Verb interface |
| --- | ---: | ---: | ---: | ---: |
| Today | 2 | 3 | 3 | 5 |
| Light trim | 3 | 4 | 4 | 5 |
| Middle | 4 | 4 | 4 | 5 |
| Hard cut | 4 | 4 | 4 | 4 |

The scores, explained:
- Readability counts the page share of the equations. Modularity counts the plant pages that import graphics.
- The hard cut's verb interface drops one point: courses lose plants a lab names.

---

## 8. Verdicts per family

- **Pendulums: keep five.**
  - Kept: `Pendulum`, `InvertedPendulum`, `CartPole`, `NoisyCartPole`, `NoisyPendulum`. `NoisyPendulum` is in the tutorial and teaching's LQG Monte Carlo.
  - Out of the supported set: `DoublePendulum` and `Acrobot`. `Acrobot` is `DoublePendulum` at input `[0, u]`, measured equal. Two benchmark scenarios use them; re-pinning those is the cost.
  - Dropped: `RotatingCartPole` and its underactuated twin (pyro's 3-D demos), and `TwoIndependentPendulums`.
  - **Real reason missed by a usage count:** none found. The GRO860 notes cite the double pendulum only for the curse of dimensionality.
- **Mass-spring-damper: keep `SingleMass`.**
  - The three floating chains are parameter twins (measured), so the catalog clean-up's own rule merges them.
  - `TwoMass` and `ThreeMass` run in no script. GRO501's procedurals write the two-mass quarter car by hand.
  - **Decision for the maintainer:** drop both chains, or keep one `n`-mass chain class if a course will use it.
  - Fix `C` and `D` on `xp` either way.
- **Equation level:**
  - Keep `DoubleIntegrator` (GRO860) and `Lorenz` (teaching).
  - Drop `TripleIntegrator` and `VanDerPol`. The catalog-hygiene row asks `VanDerPol` for "a real input or none"; no note or course uses it.
- **Three bodies:** keep in the middle (teaching's dynamics topic); drop at the hard cut.
- **Contact:** move `BouncingSpheres` to the benchmark systems. Its users are the simulation benchmarks, as the deleted engine's were.
- **Manipulators:**
  - Keep `UR5Manipulator`, `TwoLink`, `ThreeLink`, `FiveLink` and `KinematicManipulator`.
  - Drop `OneLinkManipulator`: it is a pendulum.
  - `KinematicManipulator` should take its arm in `__init__`, with no hidden delegate and no `hasattr` probes (T3).
- **Aerial:**
  - Keep `Drone2D` and `Rocket`.
  - Drop `Plane3D` and its skin (`plane_skin_3d`, `plane_airframe_3d`, `perp_axis`: about 126 lines), and the three drone variants.
  - `Plane2D`: **decision for the maintainer.** The robotics notes' plane section is "en construction", and the page is already built (273 lines plus a 60-line pygame `__main__`, which T3 calls a demo in disguise). Keep it if the chapter will use it; otherwise move it to the experimental tier.
  - The `Plane3D` drop affects the mechanical-hierarchy review (S32), whose "done when" names the plane. The boat still covers `GeneralizedMechanicalSystem`.
- **Marine:** keep `Boat2D` with the current as a parameter defaulting to zero, one class (measured equal at zero current). Three teaching scripts use the current boat, and the robotics notes draw the boat.
- **Vehicles:**
  - Keep the ladder, the racecar presets, the 3-D car with its presets, the tires and the terrain. These are a course gate, the notes' table and the research's car.
  - Merge the duplicated sensor methods.
  - Drop `MountainCar`: an RL classic that no course, note or script uses.
  - Drop `TerrainBlock`: QUESTIONS recommends it wait, and it has no car port.
  - Drop `Slope` (16 lines, tests only).
  - `MagicFormulaTire` and `LinearTire` run in no script. The tire-and-slip switch (`vehicle-models.md` §2) is planned on them, and the robotics notes teach the linear tire. Keep both: 34 lines.
  - `QuarterCar`: **decision for the maintainer.** Only a figure in the robotics notes; GRO501's quarter car is a different, two-mass model.
- **Skins:**
  - Keep what the kept plants draw with.
  - Drop `plane_skin_3d`, `plane_airframe_3d` and `car_skin_3d`. `car_skin_3d` is tests and workbench's frozen log only.
  - Move every look onto the seven shapes. The class swap is one to one (§4).

**Against round 1's and round 2's picks:**
- The seven-shape pick holds for the whole catalog.
- Round 2's `Rod` and `ExtrudedPolygon` helpers are needed.
- `Plane` (5 objects) needs a helper, a `Mesh` quad, or a thin `Box`.
- Round 1's `arrow` and `torque_arc` need today's barbs and chevron.

---

## 9. Findings for later stages

1. **The support rule and the GMC714 gate** (§1). The catalog clean-up's rule must count ROADMAP §4.2 and §4.3, or the GMC714 lab plants leave.
2. **Two graphics helpers need fixing at stage C:** round 1's `arrow` draws its barbs at ±0.5 of today's width (0.222 m, measured), and its `torque_arc` has no chevron.
3. **Plant pages import graphics:** 21 of 25 plant modules import `minilink.graphical` (measured). See §6 for the option.
4. **`BouncingSpheres` is a benchmark system,** not a catalog plant.
5. **The duplicated car sensors** (§3) are accretion from the move of the racecar's equations into `DrivetrainBicycle` on 2026-11-11. The ports themselves are a real need: the research reads them.
6. **Stale counts in the plan docs:** TODO's 50 plants are 51 today, and its 56 label copies are 72 (recounted).
7. **`consolidation.md`'s open question** "does learning to fly use `Plane2D` or the drone?" is answered: `Drone2D` (`examples/drone_learns_to_fly_with_PPO.py`, teaching `drone_ppo`).
8. **The constructors' keywords differ between the chains:** `SingleMass(mass=…)` against `TwoMass(m=…)`, with different default springs and dampers between the grounded and floating chains (the twins test needed `k=1, b=0`). This belongs to the catalog-hygiene row.

---

## 10. What I could not verify

- The GMC714 labs themselves: they run on pyro, outside these repositories. The gate is read from ROADMAP §4.3 only.
- Whether the robotics notes' plane section, or a GRO501 exercise, will use `Plane2D` or `QuarterCar`.
- The skins rewritten onto the shapes. I only mapped them; their line counts are held constant.
- The drawing saving beyond the two pendulum pages: an estimate.
- The tests and registry rows the middle would remove were not counted again. The surface review's figure is about 450 lines of test functions for a similar set.

---

## Files

All in `cleanroom/round3/gaps-catalog/`:
- `JOURNAL.md`;
- `usage.py` / `usage.txt`;
- `notes_keywords.sh` / `notes_keywords.txt`;
- `audit_textbook.py` / `audit_textbook.txt`;
- `lines_by_name.py` / `lines_by_name.txt`;
- `page_anatomy.py` / `page_anatomy.txt`;
- `test_shapes.py` / `.out` / `.json`;
- `test_twins.py` / `.out` / `.json`;
- `prototype/pendulum_looks.py`;
- `test_pendulum_looks.py` / `.out` / `.json`;
- `spectrum.py` / `spectrum.txt`.

Every Python run was headless (`MINILINK_HEADLESS=1 MPLBACKEND=Agg`), with `PYTHONPATH` set to this worktree.

