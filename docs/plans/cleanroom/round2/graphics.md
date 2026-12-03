<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Round 2, graphics: why each piece exists

**What this is:** the second-round review of the graphics proposals in the clean-room review (SYNTHESIS §5.4 "Graphics", items 1 to 11). For each proposal I looked at:
- why the piece was built: the commits, the plan docs of the time, the rulings;
- who uses it beyond the hard requirements: the tutorials, all of teaching, workbench, the research repository jaxnet, the docs, and pyro, the library minilink replaces;
- where the reason is real, a test of that case against round 1's prototype.

**Where the evidence is:** branch `claude/cleanroom-run`, folder `cleanroom/round2/graphics/`. It holds `JOURNAL.md` and five test scripts, each with its output (`*.txt`); `out_3d/` and `out_diagram/` hold the pictures and Graphviz sources. I wrote no library mathematics, so the textbook check against `dp.py` does not apply.

---

## 1. Summary

**11 proposals: 7 confirmed, 4 amended, 0 rejected.**

**Confirmed:**
- drop the Plotly animation renderer (2);
- keep Plotly for the games' live plot (3), with its reason corrected;
- keep the layered matplotlib frames (5);
- drop the 3-D matplotlib animation (6);
- one mechanism for geometry that changes over time (7);
- the middle point for the diagram's look (9);
- keep `camera=` (10).

**Amended:**
- the figure description and Plotly on static plots (1);
- Meshcat sends one pose per frame (4);
- seven shapes instead of twelve primitives (8);
- `sys.render` (11).

**Where round 1 missed a real reason, one line each:**
- **Plotly on static plots (1).** GRO501's neighbouring notebooks `control/frequency_response` and `control/sensitivity_functions` teach the Plotly figure as "the renderer to use in Colab" for hovering a Bode plot (ω, |G|, phase). The maintainer wrote that line himself on 2026-09-07. jaxnet's `minirig_analysis` passes the same `RENDERER` choice on its pole-zero map, root locus and step response.
- **Plotly live plot (3).** The reason is a measured frame budget, not "a third windowing loop". Matplotlib redraws the game's five panels in 140 ms here (about 60 ms on the maintainer's machine); Plotly takes 1.3 ms.
- **Meshcat pipelining (4).** jaxnet draws its net as one rod per frame: 524 frames on the trawl rig. Without the pipelining, the prototype takes 131 ms a live frame against today's 66 ms; with it, 54 ms.
- **Primitives (8).** jaxnet imports `Rod` in 4 modules and `ExtrudedPolygon` in 1, and these would break at import.
- **`render` (11).** jaxnet draws a net at its static equilibrium with `net.render(x, u, 0, …)`, and its headless test harness mirrors the call. pyro's `show(q)` / `show3(q)` were the same verb.
- **`camera=` (10).** It also has users round 1 did not list: jaxnet (three demos and a notebook) and `docs/make_assets.py` (four calls, the README and website figures). The verdict does not change.

**Lines.**
- Graphics' middle point moves from about 1,750 to **about 2,010 (est.)**:
  - Plotly kept on the line plots, beyond round 1's middle: about +200;
  - the pipelined window: +45 (code lines today: `PipelinedWindow` 43 + `pipelined` 5, less what round 1 already counted);
  - the `Rod` and `ExtrudedPolygon` helpers: about +10;
  - `render` as a thin facade: +5.
- The synthesis's §2.2 row, "Plotly kept: about +1,000 to 1,450", is replaced by about +200 above the middle.

---

## 2. The table

| # | Proposal | Origin | Why it was built | Users beyond the hard set | Class | Test | Revised verdict | Revised lines |
|---|---|---|---|---|---|---|---|---|
| 1 | Drop `FigureSpec` and Plotly on static plots | Plotly signals: 6945b7b3f/cdc923514, 2026-05-10/11, the maintainer ("Plotly for interactive signals"). `FigureSpec`: plotting run 2a20a599c, 2026-11-18, narrowed the same day (matplotlib the reference). Ruling 2026-11-24 (bf491d8fe) | Hover and zoom in Colab (f5ed4fc81, 2026-09-07: "the one to use in Colab"); the description was so both libraries could draw every plot | teaching `frequency_response` (Bode ×6, pole-zero map, root locus ×3, step ×2, Nyquist, trajectory) and `sensitivity_functions` (Bode ×4); jaxnet `minirig_analysis` (pole-zero map, root locus, step ×2); tutorials `basics_01`, `core_09` | mixed | none run (usage read at each call site; the notebooks' own text quoted) | **amended:** keep `renderer="plotly"` on the line plots (the four linear plots, Nyquist, `plot_trajectory`) through a line description of three layer kinds; field plots draw matplotlib directly | about +200 over the middle (description about 70, Plotly line drawer about 230 of today's 358, minus round 1's 100) |
| 2 | Drop the Plotly animation renderer | cdc923514, 2026-05-11, the maintainer; sped up 2026-11-24 (f54e0dd5e, 0bc9ccc67) | An interactive animation in the browser | tutorials `basics_01`, `core_09`; workbench commented lines only | accretion (a third player beside matplotlib's and Meshcat's) | none needed: Meshcat and the matplotlib player already play in Colab (DESIGN §7's show table) | **confirmed**; it reopens the 2026-11-24 ruling, whose stated reason is the live plot | −633 as round 1 |
| 3 | Keep Plotly for the games' live plot | 8585604bc, 2026-11-24, the maintainer's ruling | Measured: matplotlib redraws 5 panels in 60 ms every third frame of a 33 ms loop, so the session falls behind | two games, workbench friction prototype | real reason | `test_live_plot.py`: matplotlib 140 ms a redraw against Plotly 1.3 ms (5 panels); 297 against 2.6 ms (13 panels) | **confirmed**, reason corrected | as round 1 (about 120) |
| 4 | Meshcat: one pose per frame; drop the pipelined socket and the hand packing | 55ab5a9f3 (pipelining), 4e9a4a06e (hand packing), 2026-11-24, PR #146 | 98 round trips a live racecar frame: 26 → 11 ms | jaxnet: the trawl game and the femnet demos, a net drawn as one rod per frame (524 frames) | mixed | `test_meshcat_live.py`, real server, median of 40. Racecar: today 98 commands, 5.7 ms; prototype 11 commands, 2.6 ms; prototype pipelined 1.7 ms. Trawl rig: today 553 commands, 66 ms; prototype 525 commands, **131 ms**; prototype pipelined 54 ms; with the general packer 48 ms | **amended:** one pose per frame, yes; **keep the pipelined window**; drop the hand packing | +45 over round 1's Meshcat estimate; −25 for the hand packing |
| 5 | Keep the layered matplotlib frames | f32afba15, 7136554e1, caecba5a3, 67e092bdd, 2026-11-24 | Player 12.9 → 5.0 s; GIF palette; live scene 35 → 14 ms | website and README GIFs (`docs/make_assets.py` `save_gif`), notebooks | real reason | round 1's and check-2's measurements stand (3.0 to 3.5×) | **confirmed** | 237 as round 1 |
| 6 | Drop the 3-D matplotlib animation | 1f8aac300, 2026-03-05, the maintainer's first animation commit, a port of pyro's `Animator(is_3d)`; before Meshcat (2026-03-25) | pyro's 3-D views: the rotating cart-pole, the arms, GRO640 | the catalog `cartpole.py` `__main__` (`animate(is_3d=True)` on matplotlib); pyro's 3-D demos (open port rows) | mixed: a carried-over capability, now covered by Meshcat | `test_3d_matplotlib.py`: today's default 3-D view of the rotating cart-pole and the three-link arm looks straight down (`out_3d/`), the same plane the prototype's flat view draws | **confirmed**; the catalog demo moves to `renderer="meshcat"`, and pyro's 3-D ports go to Meshcat | as round 1 (about −130) |
| 7 | One mechanism for geometry that changes over time | `HorizonPolyline`, `TrajectoryPolyline` f2e17be93 (2026-06-17); overlays 7df0d26da (2026-06-29) | The MPC demo's horizon, before overlays existed | none outside minilink (workbench `log/` only) | accretion (built in this order) | none needed | **confirmed**; pyro's `forward_kinematic_lines_plus(x, u, t)` is the per-instant hook this keeps | as round 1 |
| 8 | Seven shapes instead of twelve primitives | primitives 2026-03 onward | Each renderer drew each class | jaxnet: `Rod` (`boat`, `cable`, `gate`, `net`), `ExtrudedPolygon` (`boat`), `Box`, `Sphere`, `TriangleMesh`/`cylinder_mesh`/`transform_mesh`; course `ode_simulation`: `Arrow`, `point_pose`, `ground_line`, `spring_between` | mixed | read: the round-1 bridge maps `Rod` to a `Line`, so jaxnet's rods lose their radius in Meshcat | **amended:** keep `Rod` (a `Cylinder` in 3-D) and `ExtrudedPolygon` (a `Mesh`) as helper names beside `Arrow`, `point_pose`, `ground_line` | about +10 |
| 9 | The diagram's look: the middle (port tables kept; rerouting and the exporter interface dropped) | port tables 152e609b0 (2026-02-26, the maintainer); rerouting bf46a5656 (2026-10-02, the maintainer, `expand=`); exporter interface 6945b7b3f (2026-05-10) for a planned Mermaid exporter, deleted as dead (81003f3fe) | the look; a second diagram backend | port tables: every course diagram, the website and README; rerouting: nested diagrams (jaxnet's loops around its rig); nobody passes `expand=False` | port tables: real (the maintainer's look); exporter: accretion (its second backend left) | `test_nested_diagram.py`: jaxnet trawl game today 41 nodes / 108 edges, prototype 46 / 112 | **confirmed**; dropping the rerouting undoes the maintainer's own 2026-10-02 change, a small difference in look (5 nodes in 41) that is his to call | as round 1 (about 160) |
| 10 | Keep `camera=` on `animate` | camera layers 2026 | an explicit view | jaxnet (`femnet_dynamic`, `femnet_tow`, `femnet_static`, `getting_started`), `docs/make_assets.py` ×4, showcase ×2: all a constant 4×4 | real reason | none needed (the prototype accepts and ignores it: `test_render_one_frame.py`) | **confirmed**; the callable form `camera(frames, x, u, t)` has no caller found and can go | as round 1 (2 lines) |
| 11 | Drop `sys.render(x, u, t)` | 402479cef, 2026-03-05, the maintainer: pyro's `show(q)` | drawing a state with no run | jaxnet `femnet_static.py`, `getting_started.ipynb`, its test harness `tests/headless.py`; tutorial `core_01`'s table | real reason, simpler shape exists | `test_render_one_frame.py`: a one-sample `animate` sends Meshcat the same 1,111 commands as `render` on jaxnet's rig, and draws the same matplotlib pixels except the title row | **amended:** keep the verb as a facade over a one-sample `animate`; `Animator.render_frame` goes | +5 over round 1 (about −35 against today) |

---

## 3. Per proposal

### 1. The figure description and Plotly on static plots

**History.**
- **Plotly arrived with the maintainer's own backends plan** (`docs/graphical-backends-plan.md`, deleted in 6945b7b3f, 2026-05-10): "Optional backends (e.g. Plotly for interactive signals, Mermaid for documentation-style diagrams)".
- **On 2026-09-07 (f5ed4fc81) he wrote the frequency notebook's import cell:** `BACKEND = "matplotlib"  # or "plotly" (hover; the one to use in Colab)`.
- **That notebook now lives in teaching as `control/frequency_response.ipynb`.** Its text says: "Set `RENDERER` at the top to `"plotly"` for the interactive figure (hover a point for ω, |G| and the phase). That is the renderer to use in Colab." The same notebook passes `renderer=RENDERER`:
  - `plot_bode` ×6;
  - `plot_pzmap`;
  - `plot_root_locus` ×3;
  - `plot_step_response` ×2;
  - `plot_nyquist`;
  - `plot_trajectory`.

  `sensitivity_functions` passes it on four Bode plots. These two are GRO501's neighbouring notebooks, the classical-control topic beside the course list. Round 1's own definition of the middle point includes them ("the course's neighbouring notebooks").
- **jaxnet's `minirig_analysis` copies the pattern:** `RENDERER = "matplotlib"  # or "plotly" (hover; the one to use in Colab)`, on its pole-zero map, root locus and step responses.
- **The figure description (`FigureSpec`) came later**, on 2026-11-18 (2a20a599c). Its goals were "the library never depends on a renderer" and "matplotlib and Plotly draw everything". The same day it was narrowed: matplotlib became the reference, and Plotly lost its parity promise.
- **The ruling of 2026-11-24 (bf491d8fe) states one reason:** "Plotly is the fast way to draw a live plot". The consolidation table then extends "stays" to all three Plotly pieces.

**Pyro.** Matplotlib only, so nothing carried over.

**Classification: mixed.**
- **The real reason** is hover on the linear plots in Colab, where GRO501 students work: every course notebook opens from a `\colab{}` box in the notes.
- **The accretion** is a seven-layer description drawn by two libraries. Its field layers (`Heatmap`, `Contour`, `Surface`, `Arrows`) are never drawn by Plotly in any notebook or research file found.

**The simpler shape.**
- A line description of three layer kinds (`Trace`, `RefLine`, `Note`), drawn by matplotlib and by Plotly: about 70 lines for the description.
- A Plotly drawer cut from today's 358 to about 230 (est.) by dropping `draw_heatmap`, `draw_contour`, `draw_surface`, `draw_vector_field`, `color_scale` and `colorbar_of`: about 125 code lines (`count_defs.py`).
- The field plots (cost-to-go, phase plane, port map) draw matplotlib directly, as round 1's prototype does.

This resolves §5.3 rule 1 for graphics: `renderer=` stays on the line plots with two values. On a field plot it either stays as a checked keyword or is not offered; that is the maintainer's call. The teaching cells that pass `renderer=RENDERER` keep working.

**Verdict: amended.** Option (a) stays available as a hard cut. What it costs: the interactive cells the two GRO501-neighbouring notebooks teach, and jaxnet's documented switch.

### 2. The Plotly animation renderer

**History.**
- Built by the maintainer on 2026-05-11 (cdc923514, "plotly backend", 642 lines).
- Sped up on 2026-11-24: the racecar figure went from 7.6 s to 0.3 s.

**Users.**
- `basics_01` presents it as "an interactive figure in the browser"; `core_09` shows it.
- Workbench has commented calls only. jaxnet does not use it.

**Why it is not needed.** Colab and Jupyter already play the matplotlib player inline, and Meshcat's clip as a static page (DESIGN §7's show table). No user needs a capability that only Plotly gives here.

**Verdict: confirmed drop.** Put it to the maintainer as reopening the ruling's scope: the ruling's own commit gives the live plot as its reason, not this renderer.

### 3. Plotly for the games' live plot

**History (8585604bc).** "The matplotlib live signal plot redraws its whole figure, about 60 ms for five panels, every third frame of a 33 ms loop: the session falls behind real time … The Plotly plot is a browser page that draws itself: under a millisecond a frame." The layered-frames work (67e092bdd) found it could not be layered, because the time axis scrolls.

**Test.** `test_live_plot.py`, today's `LiveSignalPlotOutput` on the racecar game, headless (Agg, 200 dpi), median of 30:

| Signals | Panels | Matplotlib | Plotly |
| --- | ---: | ---: | ---: |
| The game's own, `("slip", "grip")` | 5 | 140 ms | 1.3 ms |
| The defaults, `x` and `u` | 13 | 297 ms | 2.6 ms |

**Pyro.** pyro's `TrajectoryPlotter.update_plot` was a matplotlib redraw; nothing faster carried over.

**Verdict: confirmed keep**, on the measured reason. Round 1's stated reason should be replaced by this one.

### 4. Meshcat sends one pose per frame

**History.**
- **55ab5a9f3:** "A live frame of the racecar is 98 of those round trips … 26 ms to 11 ms".
- **4e9a4a06e:** the hand-packed poses, 15 → 7.8 ms with no browser.

Round 1 read the pipelining as a patch on the per-shape design.

**jaxnet changes that reading.**
- It draws a net as a unit `Rod` per segment, each on its own frame (`jaxnet/net.py`, `get_kinematic_geometry`). The trawl rig has 524 frames and 551 shapes.
- Its `trawl_game.py` (2026-11-23, before the pipelining) says: "Drawing is the limit: meshcat moves each of the net's rods with its own message, about 50 ms a frame, hence 8 frames a second."
- One pose per frame sends the same number of messages as one per shape when each frame holds one shape.

**Test.** `test_meshcat_live.py`:
- A real Meshcat server, with no browser.
- Live frames timed from the state to the server's last answer, including resolving the instant on both sides.
- Median of 40, after 5 warm-up frames.
- Single runs, on a 4-core cloud machine with another agent alongside: treat as direction, not exact speed.

| Scene | Today (per shape, pipelined) | Prototype (per frame, one round trip each) | Prototype, pipelined | Pipelined, general packer |
| --- | --- | --- | --- | --- |
| Racecar (10 frames, 96 shapes) | 98 commands, 5.7 ms | 11 commands, 2.6 ms | 1.7 ms | 1.9 ms |
| jaxnet trawl rig (524 frames, 551 shapes) | 553 commands, 66 ms | 525 commands, **131 ms** | 54 ms | 48 ms |

The previous run of the same script gave 55 / 144 / 61 ms on the rig.

**What it shows:**
- Without pipelining, the research scene is 2 to 2.6 times slower.
- With pipelining, the prototype's design is as fast as today's or faster.
- The hand packing makes no difference that rises above the noise.

**A defect the code already avoids.** A follow camera's shift rides in each pose, not on one scene node. Today's `draw_frame` comment records that a scene-level slide makes the browser flicker. One pose per frame keeps that rule.

**Verdict: amended.**
- One pose per frame: yes.
- Keep `PipelinedWindow` and `pipelined` (48 code lines today).
- Drop `pose_message` and `is_float_pose` (25).

### 5. The layered matplotlib frames

**Reasons in the history.**
- The player went from 12.9 s to 5.0 s (f32afba15).
- The GIF palette was fixed so a colour that appears mid-clip keeps its colour (caecba5a3).
- The live matplotlib scene went from 35 ms to 14 ms a frame (67e092bdd).

**Other users.** The README and website GIFs come from `docs/make_assets.py` `save_gif` (matplotlib).

**Pyro.** pyro drew every frame in full (`FuncAnimation`, `to_html5_video`).

**Verdict: confirmed keep.**

### 6. The 3-D matplotlib scene animation

**History.**
- The maintainer's first animation commit (1f8aac300, 2026-03-05) ported pyro's `Animator`. That animator had `is_3d` with mplot3d: the rotating cart-pole, the three-link and five-link arms, the GRO640 robot scripts and asimov all used `animate_simulation(is_3d=True)`.
- Meshcat followed on 2026-03-25.

**Users today.** No example, tutorial, teaching or research file animates in 3-D on matplotlib. The catalog's own `cartpole.py` `__main__` does: `sys.animate(is_3d=True, speed=1.0)`.

**Test.** `test_3d_matplotlib.py`: today's default 3-D view of the rotating cart-pole and the three-link arm looks straight down the z axis (`out_3d/*_today.png`). That is the same plane the prototype's flat view draws (`*_prototype.png`). The depth shows only under a camera override or when the user turns the view by hand in a window, and Meshcat offers both in the browser.

**Verdict: confirmed drop**, with two notes:
- the catalog `__main__` passes `renderer="meshcat"`;
- pyro's open 3-D port rows (`pyro-port-remaining.md` §3) target Meshcat.

### 7. One mechanism for geometry that changes over time

**History.** `HorizonPolyline` and `TrajectoryPolyline` (f2e17be93, 2026-06-17) came first; the overlay mechanism (7df0d26da, 2026-06-29) then wrapped them. This confirms round 1's "built in this order".

**Pyro.** pyro had one hook, `forward_kinematic_lines_plus(x, u, t)`, which is what `get_dynamic_geometry` keeps.

**Users.** None outside minilink besides workbench `log/`.

**Verdict: confirmed.** It still has to land with the planners' overlays (§5.3 rule 3).

### 8. Seven shapes instead of twelve primitives

**What round 1 kept.** `Arrow`, `point_pose`, `spring_between` and, by check-2, `ground_line`, for the course notebook `ode_simulation`.

**What round 2 adds.** jaxnet's library modules import, by deep path:
- `Rod`: `boat`, `cable`, `gate`, `net`;
- `ExtrudedPolygon`: `boat`;
- `Box`, `Sphere`;
- `TriangleMesh`, `cylinder_mesh`, `transform_mesh`.

The net's every segment is a unit `Rod` with a radius, stretched by its pose. Round 1's bridge maps `Rod` to a `Line`, so the radius is lost in Meshcat, although its own comment says "a cylinder in 3-D".

**Pyro.** pyro drew lines only (`forward_kinematic_lines`). The shape classes are minilink's own.

**Verdict: amended.** The seven shapes, plus:
- `Rod(length, radius)`, a helper returning a `Cylinder` along −y (a `Line` on flat views);
- `ExtrudedPolygon`, a helper returning a `Mesh`.

Both are kept as names beside the course's. That is about 10 lines. Decide it together with the glyph/solid rename planned for the v0.9 freeze (S30).

### 9. The diagram's look

**History.**
- **HTML port tables:** since 2026-02-26 (the maintainer); the look of the website's and README's diagram figure.
- **Rerouting into nested diagrams:** bf46a5656, 2026-10-02, by the maintainer: "the wires go straight from the outer ports to the inner block ports instead of stopping at boundary nodes".
- **The exporter interface and topology snapshot:** built on 2026-05-10 for a second, Mermaid exporter. That exporter was later deleted as dead (81003f3fe), which left an interface with one backend: accretion confirmed.

**Users.** Nobody passes `expand=False`. jaxnet draws nested diagrams: the trawl game, and the loops around its rig in the analysis notebooks.

**Test.** `test_nested_diagram.py` on jaxnet's trawl game: today 41 nodes and 108 edges, the prototype 46 and 112, with one cluster each. The difference is five boundary nodes.

**Verdict: confirmed middle.**
- Keep the port tables (the maintainer's look).
- Drop the exporter interface.
- Dropping the rerouting (about 100 code lines: `expand_nested_diagrams` 55, `abstract_boundary_ports` 44) undoes his own 2026-10-02 change. Present it to him as a look choice of small visible effect.

### 10. `camera=` on `animate`

**Users** (all pass a constant 4×4):
- jaxnet: `femnet_dynamic`, `femnet_tow`, `femnet_static` (on `render`), `getting_started` (twice);
- `docs/make_assets.py`: the cart-pole, UR5 and rocket figures, via `camera_matrix` and `oblique_camera`;
- the showcase tutorial, twice.

**The callable form** `camera(frames, x, u, t)`, in `camera.py`: no caller found in examples, tutorials, docs, teaching, workbench `prototypes/` and `courses/`, or jaxnet.

**Verdict: confirmed keep**, the constant form. The callable form can go: a public behaviour, the maintainer's decision.

### 11. `sys.render(x, u, t)`

**History.** It was built with `animate` on 2026-03-05 (402479cef, "basic animation shortcut working") as pyro's `show(q)` / `show3(q)`. Those drew a configuration and were used by pyro's `mechanical.py`, `suspension.py`, `helicopter_tunnel.py` and `asimov.py` demos.

**Users.** jaxnet's `femnet_static.py` and `getting_started.ipynb` draw a solved equilibrium, a state with no run, through `render`. jaxnet's `tests/headless.py` mirrors `render` and saves its page.

**Test.** `test_render_one_frame.py`:
- **On Meshcat:** a one-sample `Trajectory` through `animate` sends the same 1,111 commands as `render`, on jaxnet's rig with a 4×4 camera.
- **On matplotlib:** the pixels match except rows 18 to 37, the scene title ("Pendulum, t = 0.00 s" against "Pendulum").
- **On round 1's prototype:** `animate` draws a one-sample run on both renderers, but ignores `camera=`.

**Verdict: amended.**
- Round 1 is right that a one-frame `animate` covers the drawing.
- The verb itself has a research use and a lineage: keep `sys.render(x, u, t, …)` as a facade, `animate(Trajectory(t=[t], x=x[:, None], u=u[:, None]), …)`.
- `Animator.render_frame` (about 35 lines) goes.

---

## 4. What I could not verify

- **Meshcat with a browser attached.** The timings ran on a server with no browser. The history's own numbers with a browser (26 → 11 ms on the racecar) were not reproduced. Colab's Meshcat paths were not run.
- **The live plot on a real window.** Agg at 200 dpi stands in for the maintainer's Qt window. The commit's 60 ms was not reproduced on his machine. The Plotly side times the session's hand-off only, not the browser's draw.
- **The amended Plotly line-plot shape.** It is not prototyped. The about +200 lines is an estimate from today's per-function counts (`cleanroom/check-2/count_defs.py`).
- **jaxnet's full demos.** They were not run through the prototype. Only the trawl rig's scene, its single frame and its nested diagram were built.
- **The diagram pictures.** They were compared as node and edge counts. The rendered PNGs, 4,000 to 5,000 pixels wide, were not judged by eye.
- **Branches read.** Workbench and teaching were read on their checked-out branch (`claude/inspiring-mayer-ks1ito`). It contains `dev-alex`; workbench adds `log/` entries, and teaching differs from `origin/dev-alex` in 15 files. No branch was switched.
- **Timings in general.** Single machine, medians of 30 to 40 after warm-up, with another agent possibly running. Read them as direction, not exact speed.

**Decisions taken during the run:**
- The jaxnet trawl rig is `flying_trawl_system(solver="dynamic", speed=0.0)`, the rig of `trawl_game.py`, moved by a uniform shift so that every pose changes.
- The live-frame timer includes resolving the instant on both sides.
- The diagram PNGs were deleted; their `.dot` sources are kept.

