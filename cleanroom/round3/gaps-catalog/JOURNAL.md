# Journal: round 3, stage A2 (cover the gaps: the catalog plants and skins)

Areas: `minilink/dynamics/catalog/` (the plants) and `minilink/graphical/catalog/` (the skins).

## Done
- Worktree at /home/user/cleanroom-wt/r3-gaps-catalog on claude/cleanroom-run (e444fcfb9).
- Read the round-3, round-2 and round-1 plans, CONSTITUTION, RULES §5, the two syntheses'
  parts on the catalog and graphics' seven shapes (round 1 prototype shapes.py, round 2 item 8).
- Lines measured with check-1's counter (code lines): plants 6,458 (35 files), skins 1,800 (6 files).

- usage.py / usage.txt: callers of every top-level class and function of both folders by
  tier (notebook code cells only). jaxnet imports nothing from either catalog (grep of
  `dynamics.catalog|minilink.catalog|graphical.catalog` on dev: none).
- notes_keywords.sh / .txt: files per physical system in the class notes and the website.
- Read ROADMAP's catalog rows (K8, the ledger line, the vehicle ladder), TODO K8/K9/S64/S32/C6/T3/S43/S30/S44.

- History: first commit per file; the 2026-05-31 pyro import (604590c50) brought most
  plants; minilink's own: UR5 (2026-07-25), ThreeBody, Lorenz, Plane3D (2026-07-27),
  BicycleDynRate (07-18), the UdeS racecar (09-20), the 3-D car, presets, tires, terrain and
  DrivetrainBicycle (11-11), the Noisy* and KinematicManipulator names (10-23),
  BouncingSpheres (12-03, distilled from the deleted contact engine).
- audit_textbook.py / .txt: 288 equation paths, 226 (78 %) with no mechanical fault.
- Catalog contract tests (test_catalog_backends, test_dynamics_catalog): 198 passed, 59
  subtests, 21 s on 2 workers (measured).
- lines_by_name.py / .txt and page_anatomy.py / .txt: equations 2,527 of 6,458 (39 %).

- test_shapes.py: 57 looks, 775 drawing objects of 11 classes, every one converted onto the
  seven shapes (round 1's bridge, round 2's Rod amendment), extent kept; 0 failures.
- test_twins.py: ten subclass cases equal their parent at a number, an input or a port
  (max |Δf| = |Δh| = 0 on 200 points each).
- prototype/pendulum_looks.py + test_pendulum_looks.py: the pendulum's and cart-pole's
  drawing on the seven shapes, identical to today but the arrow's barbs (round 1's arrow
  helper draws them half as wide: 0.22 m); 43 lines at 88 columns against today's 98.
- spectrum.py / .txt: kept lines of today's code per support tier (hard 4,393; teaching
  tier 6,240; all 8,258), per family, and the drawing and label-copy lines inside them.
- ROADMAP §4.3 (GMC714) names KinematicBicycle, TwoLink, ThreeLink, UR5,
  LongitudinalTorqueCar, DynamicBicycle, Pendulum, CartPole: a gate outside round 1's hard set.

- Report and handoff returned to the orchestrator (report.md is saved by it).

## Next
- Nothing: stage A2's gaps agent is done.

## Decisions taken during the run
- Teaching read at origin/dev-alex (e5dbe80), workbench dev-alex, jaxnet dev; nothing switched.
- The support tiers are cumulative and each names its evidence (spectrum.py's docstring).
- The skins are held at today's size at every point: rewriting them onto the shapes is a
  one-to-one class swap (test_shapes), not measured as a rewrite.
- The drawing saving inside a kept page is an estimate, 25 to 55 % of its hook lines: the
  upper end is the measured pendulum pages, the lower end a guess for denser pages.
