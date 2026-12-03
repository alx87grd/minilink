# Round 2, graphics: journal

Batch: cleanroom/SYNTHESIS.md §5.4 "Graphics", items 1 to 11 (round-1 area graphics).

## Done
- Setup: worktree /home/user/cleanroom-wt/r2-graphics on claude/cleanroom-run (45bfea037).
- Read: round-2 plan, round-1 plan §1-2, SYNTHESIS (§1-3, §5.3, §5.4 graphics, §6-7),
  graphics report, check-2 §5.

- Item 4 (Meshcat one pose per frame): history read (PR #146, 2026-11-24: pipelining 55ab5a9f3 for
  the racecar's 98 round trips, 26 -> 11 ms; hand packing 4e9a4a06e). jaxnet draws its net as one
  unit Rod per frame (524 frames, 551 shapes on the trawl rig; trawl_game.py: "meshcat moves each
  of the net's rods with its own message, about 50 ms a frame"). test_meshcat_live.py, real
  Meshcat server, median of 40: racecar today 98 cmds 5.7 ms, prototype 11 cmds 2.6 ms, prototype
  pipelined 1.7 ms; trawl rig today 553 cmds 66 ms, prototype 525 cmds 131 ms (2.4x slower),
  prototype pipelined 54 ms, pipelined with the general packer 48 ms. Verdict: amended (one pose
  per frame yes; keep the pipelined window; the hand packing can go).
- Found: jaxnet uses sys.render (femnet_static.py, getting_started.ipynb, its headless harness
  mirrors render) and animate(camera=4x4) (3 demos + notebook); docs/make_assets.py passes camera=
  4 times; jaxnet imports Rod (5 files), ExtrudedPolygon, Box, Sphere, TriangleMesh; jaxnet's
  minirig_analysis passes renderer=RENDERER ("plotly: hover; the one to use in Colab").
- pyro: Animator matplotlib 2-D and 3-D (is_3d, mplot3d), show(q)/show3(q) one-frame drawing,
  no Plotly, no Meshcat; sys2game pygame. minilink's mplot3d path is the maintainer's own first
  animation commit (1f8aac300, 2026-03-05), before Meshcat (2026-03-25); catalog RotatingCartPole
  __main__ calls animate(is_3d=True) on matplotlib.

- Item 11 (render): built 2026-03-05 (402479cef, "basic animation shortcut"), pyro's show(q).
  test_render_one_frame.py: a one-sample animate draws the same Meshcat commands as render on
  jaxnet's rig (1111/1111) and the same matplotlib pixels but the title row; the prototype draws
  a one-sample run but ignores camera=. Verdict: amended (keep the verb as a facade over a
  one-sample animate; Animator.render_frame goes).
- Item 6 (3-D matplotlib): test_3d_matplotlib.py: today's default 3-D view of the rotating
  cart-pole and the three-link arm looks straight down (top view, depth invisible), the prototype's
  flat view shows the same plane; out_3d/*.png. Drop confirmed; the catalog __main__ moves to
  Meshcat; pyro's 3-D ports go to Meshcat.

## Next
- Live plot timing; history of FigureSpec, Plotly animation, diagrams, overlays, shapes,
  layered frames.

## Decisions taken during the run
