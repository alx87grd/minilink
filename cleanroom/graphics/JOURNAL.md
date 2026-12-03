# Graphics clean room: journal

## Done
- Worktree set up at /home/user/cleanroom-wt/graphics.
- Requirements read: context.md, both inventories (graphics calls aggregated from the JSON), the
  hard scripts' drawing calls, the course notebooks' skins and record use.
- design.md written and pushed before opening minilink/graphical/, core/facades/ or DESIGN §7.

## Next
- Prototype in prototype/ on: pendulum_classical_control (linear plots, phase plane, diagram,
  2-D animation), pendulum_value_iteration (fields, grid animations), racecar_dynamic_mpc
  (Meshcat 3-D with overlays), game_cartpole (pygame live).
- run_requirements.py comparing prototype output with today's.

## Decisions taken during the run
- Did not read DESIGN §7 before the design: it describes the current graphics code, and the
  brief keeps the area's current shape out of the design step.
- The prototype compares figures as data (line data, image arrays, frame poses), with the
  simulated trajectory shared between both sides: graphics is downstream of the run.
