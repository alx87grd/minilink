# Stage C3 journal: graphics on the integrated prototype, then the full sweep

Worktree: /home/user/cleanroom-wt/r3-integrate-sweep (detached, rebased on origin/claude/cleanroom-run).
Started from e8b5b3b71 (stage C2's last commit).

## Plan

1. Graphics into `cleanroom/integrated/integrated/graphics/`: round 1's minigfx with round 2's
   amendments (helpers `rod`, `ground_line`, `torque_arc` with chevron, `arrow` with today's barbs,
   `point_pose`, `spring_between`, `extruded`; Meshcat one pose per frame on the pipelined window;
   constant `camera=`; `render` as a one-sample `animate`; port tables in the diagram).
   Verbs swapped onto the facade classes by `activate`.
2. Harness: C2's run_case.py plus a figure fingerprint (every matplotlib figure's lines, images,
   fields, contours; every animation's frame count and last extents; Meshcat commands recorded).
3. Sweep, both sides, seeded: 15 examples, 19 course notebooks, 18 tutorials, jaxnet demos and
   pytest, workbench prototypes and course scripts.
4. One table; BORROWED.md updated.

## Done

- (nothing yet)

## Next

- Build the graphics package.

## Decisions taken during the run

- (none yet)
