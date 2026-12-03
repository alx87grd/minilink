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

## Next
- Shapes: which primitive classes each plant's drawing and each skin uses (run them).

## Decisions taken during the run
