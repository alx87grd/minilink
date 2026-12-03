# Graphics clean room: journal

## Done
- Worktree set up at /home/user/cleanroom-wt/graphics.
- Requirements read: context.md, both inventories (graphics calls aggregated from the JSON), the
  hard scripts' drawing calls, the course notebooks' skins and record use.
- design.md written and pushed before opening minilink/graphical/, core/facades/ or DESIGN §7.
- Prototype (prototype/minigfx, prototype/verbs.py, 1 440 lines with the harness bridge).
- run_requirements.py: the four scripts (pendulum_classical_control, pendulum_value_iteration,
  racecar_dynamic_mpc, game_cartpole) run once with today's minilink; every drawing verb is drawn
  again by the prototype from the same arguments and compared as data. All four pass; the
  summary is results/summary.txt.

## Next
- Step 4: read minilink/graphical/ and the facades, list every feature/option/backend/layer the
  prototype lacks, measured lines both sides (count method: non-blank, non-comment lines by a
  tokenizer-free script, plus raw wc -l).
- Step 5 spectrum, step 6 report (returned in report_markdown, not written).

## Decisions taken during the run
- Did not read DESIGN §7 before the design: it describes the current graphics code, and the
  brief keeps the area's current shape out of the design step.
- The prototype compares figures as data (line data, image arrays, frame poses), with the
  simulated trajectory shared between both sides: graphics is downstream of the run.
- Images are compared as drawn (clipped to the colour scale): today keeps raw J values beyond
  vmax, the prototype clips; the colours are the same.
- Today's Meshcat clip is lazy (built on show or save): the runner builds it to compare.
  Commands are recorded by a fake Meshcat window, so no server starts.
- The games run with tf forced to 2.0 s, as the inventory ran them.
- Fixed two prototype bugs found by the runner (an open input in a diagram; Meshcat's frame
  set_property signature) and added a colour bar to the 3-D surface for parity.
