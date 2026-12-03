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

- Measured: Meshcat clip size and live traffic (run_requirements.py, game_udes_racecar added),
  the notebook player and GIF (measure_players.py, results/players.md).
- Step 4 read: minilink/graphical/ outlined module by module; lines counted with
  count_lines.py (raw, and code = no blank, comment or docstring line); coverage of each module
  in the hard set, tutorials and courses read from the inventories.

- Final run of the five scripts (results/summary.txt); report composed and returned in the
  result's report_markdown (the harness refuses report files from subagents).

## Next
- Nothing: the work is done; the orchestrator saves report.md from the returned result.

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
- The prototype's animation figure is 6 x 4.5 in at 150 dpi, today's size, so the player
  comparison measures the layering and not the pixel count (the machine's rcParams say 200 dpi).
- Fixed the prototype's notebook display of a Meshcat clip (render_static, a page of its own):
  the first version handed IPython the viewer, which needs a reachable server.
