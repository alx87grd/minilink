<!-- Saved by the orchestrating session from the agent's final message: the harness refuses report files written by subagents. -->

# Graphics from scratch: the clean-room report

**The short version.** The scripts and course notebooks the library must keep working (the hard set) draw with matplotlib, Meshcat, pygame and Graphviz. Plotly appears in only one place: the live signal plot of two games. I designed the graphics layer from scratch for that set, built it, and ran it beside today's code on five hard scripts. It draws the same data: every data line, image and contour matches today's to 1e-9, and the animations have the same frames, the same extents and the same final poses. It is 705 code lines against today's 7,306. Adding what the hard set needs and the prototype does not cover brings it to about **1,350 lines (estimated)**. That covers the live plot, Meshcat camera follow, thick Meshcat lines, mesh files, the fast notebook player and a few signal-name forms.

Most of the difference exists because of the order the library was built in, not because a requirement asks for it:

- a figure description (`FigureSpec`) drawn by two libraries, built so that Plotly could draw static plots;
- a Plotly animation renderer;
- a 3-D matplotlib animation path that nothing anywhere calls;
- a Meshcat renderer that sends one pose per shape and then needed a pipelined socket and hand-packed messages to stay fast.

Two of today's layers pay for themselves when measured, and I recommend keeping them:

- the matplotlib "layered frames" make the notebook player of an animation 2.8 to 2.9 times faster;
- Meshcat's flipbook page reuse makes a racecar clip 30% smaller.

The decisions that are yours are in section 6, each with my pick.

How lines are counted: `cleanroom/graphics/count_lines.py`. "Code" means no blank line, no comment-only line and no docstring line; raw counts are given where useful. "Est." marks an estimate.

---

## 1. What was done, and what it shows

**Order followed** (PLAN §3):
1. Requirements from the inventories, the scripts and the course notebooks.
2. `design.md`, written and pushed before any of `minilink/graphical/` was opened.
3. The prototype: `prototype/minigfx` for the machinery, `prototype/verbs.py` for the drawing verbs.
4. `run_requirements.py`.
5. Only then today's code, read and counted.

**The runner** (`cleanroom/graphics/run_requirements.py`) runs each script once with today's minilink, headless. It wraps every drawing verb the script calls. The wrapper calls today's verb (the script keeps that record), then calls the prototype's verb with the same arguments and `show=False`. Both figures are then compared as data. The simulated run is shared between the two sides, since graphics only reads it.

How each kind of output is compared:
- **Plot:** every data line (or marker set) as (points, Σx, Σy), every image as its cells clipped to its colour scale, every vector field and contour path. Tolerance: relative 1e-9.
- **Matplotlib animation:** frame count, extent of the scene at the first and last frame, last frame saved as PNG.
- **Meshcat clip:** frames, shapes sent, packed bytes, and the final positions of the animated nodes rounded to 1e-6. The commands go to a recording window, so no server starts.
- **Live view:** frames drawn. For Meshcat, also commands and kB per frame.
- **Diagram:** nodes and edges.

**Results** (`results/summary.txt`, final run; times are today / prototype, single run, this 4-core cloud machine):

| Script | Calls | Result |
| --- | --- | --- |
| `pendulum_classical_control` | phase plane, pole-zero ×2, Bode ×3, step ×2, root locus, diagrams ×3, trajectory, animation, modal animation (2 modes), region of attraction | Every prototype item is in today's figure. The step response is the one difference: today draws one more line. Animation frames 180/180 and 68/68, extents equal to 1e-3. Diagram nodes and edges equal. |
| `pendulum_value_iteration` | two sweep animations, 3-D cost-to-go, diagram, trajectory, control law with run, animation | Sweep animations: 164/164 frames, last image equal. Control law: 3/3 items; today adds the start and end markers. 3-D surface: the same picture (checked by eye); only the colour bar range differs. |
| `racecar_dynamic_mpc` | diagram, trajectory (11 rows), Meshcat clip with overlays | Trajectory 11/11. Clip 237/237 frames; the car's six moving bodies end at the same positions to 1e-6. Clip size today 5.75 MB, prototype 8.27 MB (no page reuse). Diagram: same blocks and wires, see §3.6. |
| `game_cartpole` | live pygame view, trajectory | 61/61 live frames; the same pose on the last frame (checked by eye). Trajectory 5/5. |
| `game_udes_racecar` | live Meshcat view | 61/60 frames (the prototype's counter starts one frame later). **98 commands and 20.0 kB per frame today, 11.2 commands and 2.2 kB in the prototype.** |

**The notebook player and GIF** (`measure_players.py`, `results/players.md`). Same run, same figure size (6 × 4.5 in) and resolution (150 dpi) on both sides. Median of 3, warm. Today draws a clip in layers; the prototype uses plain `FuncAnimation.to_jshtml()` and Pillow.

| Run | Frames | Player today | Player prototype | Player size today / prototype | GIF today / prototype |
| --- | --- | --- | --- | --- | --- |
| pendulum, 6 s | 180 | 3.7 s | 10.9 s | 6.6 / 9.3 MB | 7.1 / 12.5 s |
| cart-pole, 10 s | 305 | 7.5 s | 21.1 s | 11.4 / 14.1 MB | 15.6 / 24.3 s |

Two bugs in the prototype were found by the runner and fixed: a diagram with an open input, and Meshcat's frame `set_property` signature. One more was found by reading today's code and fixed: the notebook display of a Meshcat clip must be a static page.

---

## 2. The proposed shape

The public verbs stay as they are: `sys.plot_trajectory()`, `sys.animate()`, `L.plot_bode()`, `planner.plot_cost_to_go()`. So do the three drawing hooks on a plant's page (`tf`, `get_kinematic_geometry`, `get_dynamic_geometry`).

Behind them are three pieces that never import each other:

1. **Figures.** One function per kind of picture. Each takes arrays and an optional `ax`, draws with matplotlib, and returns one record `Figure(figure, axes, renderer)` with `.show()` and `.save()`.
   - `signals`: stacked time plots.
   - `phase_plane`: a field `f(x,u)` on two axes, runs over it.
   - `fields`: heatmap or surface, a level set, a sequence of grids animated.
   - `linear`: Bode, pole-zero map, root locus, step response.
   - The computation stays with its tool. The verb computes, then draws. Nothing in graphics reaches back into a system.
2. **Scenes.**
   - Seven shapes, all data: `Line`, `Point`, `Circle`, `Sphere`, `Box`, `Cylinder`, `Mesh`. Each has a fixed `pose` inside its frame, a `fit` flag, and `outline()`.
   - Helper functions return shapes: `arrow`, `torque_arc`, `spring_between`, `extruded`.
   - `frames_of(sys, traj, overlays, speed)` turns a run into instants of posed shapes.
   - An overlay has the same two hooks a plant has. There is no second mechanism for geometry that changes over time.
   - One `View` per drawing library (matplotlib, Meshcat, pygame) with `draw(instant)` and `live(instant)`. The offline `animate`, the realtime runner and the Gymnasium `render()` all draw into the same view.
   - `renderer=` picks a module from a literal dict of three names. There is no registry and there are no capability flags.
3. **Diagrams.** A Graphviz graph walked from `subsystems` and `connections`.

**Where it shows:** a single `display(record)` function. Headless, it does nothing. In IPython, it shows the figure inline and closes it: an animation as its player, a Meshcat clip as a static page. In a script, it opens a window, the Meshcat page or the PDF.

**Size:**

| Part | Prototype, measured (code) | Added for the hard set (est.) | Hard-cut total |
| --- | --- | --- | --- |
| Records and show (`figures.py`) | 79 | 20: `show="inline"`/`"window"`, a recorded ruling | ~100 |
| Signals, phase plane, fields, linear | 147 | 25: `(System, port)` pairs and nested `"a/b:port"` | ~170 |
| Shapes, scene, animation, flat helper | 224 | 10: `Arrow` and `point_pose` kept as names | ~235 |
| Matplotlib view | 69 | 237: today's layered frames, kept | ~305 |
| Meshcat view | 86 | 90: follow camera and Colab live iframe 30, page reuse 20, thick lines as strips 40 | ~175 |
| Pygame view | 45 | — | ~45 |
| Diagram | 52 | 10: summing-junction signs | ~60 |
| Live signal plot (matplotlib, Plotly) | 0 | 120 | ~120 |
| Mesh files (STL, COLLADA) | 0 (the bridge used today's loader) | 130: today's readers | ~130 |
| **Total** | **705** | **~640** | **~1,350** |

Plus the verbs (233 measured in `verbs.py`). In the library these bodies sit in the facades, analysis and planners: today's drawing code outside `graphical/` is 2,559 code lines spread over 11 modules. The catalog skins (1,934 code lines today) are drawings, judged on robustness. They would be rewritten onto the seven shapes at about the same size.

**Scores, 1 to 5:**

| | Simplicity | Readability | Modularity | Verb interface |
| --- | --- | --- | --- | --- |
| Today | 2 | 2 | 3 | 4 |
| Hard cut | 5 | 4 | 4 | 4 |
| Middle | 4 | 4 | 4 | 4 |
| Light trim | 2 | 3 | 3 | 4 |

- Readability: a student or maintainer follows one function per picture, with no description layer to translate.
- Modularity: three pieces with no imports between them, and renderers chosen by name.
- The verbs are the same at every point. Only option values change (§6).

---

## 3. What today has that the prototype lacks, module by module

Counts are code lines, today's side measured. "Needed by" uses this vocabulary:
- **hard:** an example, a game, or a course notebook;
- **tutorial:** `tutorials/`;
- **teaching:** other teaching notebooks;
- **workbench**;
- **nothing.**

The inventories ran headless, so their coverage undercounts the show paths and the notebook player.

### 3.1 The figure description and its two renderers: 825 lines (`figure.py` 166, `figure_renderers/matplotlib.py` 301, `figure_renderers/plotly.py` 358)

**What it is.** Plots are described as data (`FigureSpec`, `Panel`, and seven layer kinds: `Trace`, `RefLine`, `Note`, `Heatmap`, `Contour`, `Surface`, `Arrows`). Then matplotlib or Plotly draws the description. Fifteen modules in other areas build descriptions instead of drawing.

**What it is for.** One thing: drawing the same plot with Plotly.
- Hard set: no static plot is drawn with Plotly. The two games use Plotly only for the live plot.
- Tutorials: `basics_01_minilink` and `core_09_plots_and_animations` pass `renderer="plotly"`; `core_09` builds a `FigureSpec` by hand.
- Teaching, off the course lists: `control/frequency_response.ipynb` and `sensitivity_functions.ipynb` keep `RENDERER = "matplotlib"` with Plotly as a commented choice, "hover; the one to use in Colab".
- Workbench: only commented lines.

**What a fresh design does.** It draws matplotlib directly. The verbs keep `ax=` composition, which is what the notebooks use (`scene.plot(...).axes`, `ax.plot_wireframe`).

**Built in this order because:** the description was added so a second library could draw every plot. That library serves no hard requirement.

### 3.2 The records and the show step: 456 lines (`common/` 378, `control/style.py` 44, `colormaps.py`, package `__init__`s)

| Today | Lines | Needed by | Fresh design |
| --- | --- | --- | --- |
| Four environments: script, IPython, Jupyter, Colab. A table of where each renderer can show, with refusal messages. | ~109 | hard (where figures appear) | Three cases: headless, IPython, script. Colab needs no case of its own once Meshcat shows as a static page. |
| `show="inline"` / `"window"` places | ~25 | a ruling (`plot_diagram(show="inline")`) | Kept (~20 lines). |
| `PlotResult` and `AnimationResult`, `NoAxes`, `Clip` and `BuiltClip` (two clip classes, one for clips built outside the animator), lazy clip building | ~155 | hard (the record, `.axes`, `.show()`) | One `Figure` record. A clip is built when the verb is called. |
| `save`: PNG/PDF/SVG, HTML, GIF/MP4 through the layered writers, Plotly HTML or kaleido, Graphviz | ~45 | tutorial (`core_09`) | `Figure.save` dispatching on the renderer (in the prototype). MP4 through matplotlib's ffmpeg writer. |
| Styles: tall-stack figure sizes, animation axes, control-figure phase ticks and padded limits | ~90 | hard (looks) | A figure size per kind of picture. Phase ticks and padding are cheap to keep (~30). |

### 3.3 Time signals and live plots: 655 lines (`signals/` 611, `live_plots.py` 26), plus `simulation/realtime/live_plot.py` 163 outside the area

| Today | Needed by | Prototype | Fresh design |
| --- | --- | --- | --- |
| Signal names: `x`, `u`, `"block:port"`; block outputs the run did not record, filled by `reconstruct_internal_signals`; nested `"a/b/c:port"`; `(System, port)` pairs; state and port labels | hard (`robot_arm_impedance` passes pairs; course notebooks pass `"plant:x"`, `"controller:u"`, `"speed"`, a set) | `x`, `u`, `"block:port"`, trajectory signals. Block outputs are evaluated sample by sample, where today calls core's vectorized reconstruction. | Add pairs and nested paths (~25). Call core's reconstruction. |
| Colours: state blue, input red, other signals from one palette, a lighter shade per component (45 lines) | looks, all courses | colour cycle | Keep (cheap, one look across courses). |
| Live plot, three handle kinds: matplotlib; Plotly `FigureWidget`; Plotly page polled from a localhost HTTP server (168 lines for Plotly) | hard: `game_udes_racecar` and `game_offroad` pass `plot_renderer="plotly"`; workbench friction prototype | **not prototyped** | One rolling plot per library (~120, est.). See §6, decision 3. |
| Separate live plots for RRT (59), trajectory optimization (48) and the realtime simulator (163) in other areas | tutorials (RRT), trajectory optimization's `verbose` live view | — | One live plot that each calls. |

### 3.4 Phase plane: 259 lines; prototype 30 + the verb's 25

Today adds argument checks with messages (grid shape, axes, bounds order, field shape) and bounds taken from the state, else the run, else ±10 with 5% padding. The prototype takes bounds from the state box, else the run, and draws the same quiver (1/1 item matched). The checks are worth ~30 lines in a fresh design, as messages a student reads.

### 3.5 Port map: 437 lines (`plot_control_law` on a controller, `plot_input_output_map`)

- `plot_control_law` on a controller block: **hard**, 8 course sites (`x_axis=2, y_axis=5, u_axis=`, `bounds`, `vmin`/`vmax`). It finds what the law reads (a measurement or an error, a reference held at its value), sweeps a slice, and draws a heatmap.
- `plot_input_output_map`: one tutorial.

The prototype drew value iteration's control law from the grid, not through this path. The drawing is the prototype's `fields.draw_heatmap`. The sweep and the reading of law roles belong with the controllers (the control area), at about 120 lines (est.).

### 3.6 Diagrams: 550 lines (`topology.py` 312, `dot.py` 189, `export.py` 31); prototype 52

| Today | Needed by | Fresh design |
| --- | --- | --- |
| A backend-neutral topology snapshot (`DiagramTopology`, nodes, ports, edges, clusters) and an exporter interface (`TopologyExporter`, `export_diagram_topology(backend=)`) with one backend, Graphviz | tests only | Walk the diagram straight into Graphviz. An interface for one backend is a layer from the build order. |
| HTML port tables (each port a cell, a grey header) | looks, ~35 hard sites | Record labels (`{in|name|out}`). Choosing the look is yours. |
| Nested diagrams: the wire rerouted to the inner block's port, unread boundary ports hidden (~130) | looks (racecar MPC loop: today 5 nodes and 6 edges, prototype 10 and 11, same blocks and wires) | Boundary nodes inside the cluster. Rerouting is a choice of look. |
| Summing junction with `+`/`−` signs | hard (every `C @ H` loop) | Keep (~10). |
| PDF opened in the viewer, at a per-user path named by a hash | script use | `graph.view()`. |

### 3.7 The animation core: 1,108 lines; prototype 224

| Today | Needed by | Fresh design |
| --- | --- | --- |
| 12 primitive classes: `CustomLine`, `Point`, `Circle`, `Sphere`, `Rod`, `Plane`, `Box`, `ExtrudedPolygon`, `Arrow`, `TorqueArrow`, `HorizonPolyline`, `TrajectoryPolyline`. Also `TriangleMesh` in `meshes.py`. Each renderer draws each class (423 lines plus the renderers' cases). | hard: the catalog plants; course notebooks use `Box`, `Arrow`, `spring_between`, `Line`, `Point`, `Circle`, `point_pose` | Seven shapes. `Rod`, `Plane`, `ExtrudedPolygon` become `Line`/`Cylinder`/`Mesh` or helpers. **Keep `Arrow` as a callable name**: `ode_simulation.ipynb` calls `Arrow(base=, vector=, scale=, color=)`. |
| Geometry that changes over time, two ways: primitives with `points_at(t)` (`HorizonPolyline`, `TrajectoryPolyline`), which the `SceneHistory` overlay rebuilds into `CustomLine` every frame; and the overlays' `get_dynamic_geometry(t)` | hard (the MPC overlays) | One way: the overlay's `get_dynamic_geometry(t)` returns plain lines. Built in this order because the time-indexed primitives came first and the overlay wrapped them. |
| Camera, described in its own docstring as four layers: `camera_*` attributes, a resolver, an `animate(camera=)` override (a 4×4 or a callable), and choice between blocks by `camera_priority` | hard: target, scale, plot axes, follow. `camera=` in the showcase tutorial only. `camera_priority` tie-breaks inside diagrams. | Attributes and auto-fit (in the prototype). `camera=` is two lines in the middle point. `camera_priority`: core's question, listed in design §5. |
| `AnimationRenderer` base with `open_scene`, `draw_frame`, `present`, `poll_events`, `orbit_camera`, `build_clip`, `show_clip`, `save_clip`, `supports_interactive`, plus `make_renderer` | hard | `View(static, camera)` with `draw`, `live`, and a module-level `play`. A renderer with no `play` raises with the alternative. |
| `render_frame` (`sys.render(x, u, t)`), one frame | nothing in the hard set (ROADMAP lists `render` among the verbs no pillar needs) | Not built. A single-frame `animate` covers it. |
| Frame schedule (`timing.py`) | hard | `frames_of`: ~30 fps at `speed`, the last sample always kept. Same counts (180, 68, 305, 237). |

### 3.8 The renderers

| Renderer | Today | Prototype | Lacks | Needed by |
| --- | --- | --- | --- | --- |
| Matplotlib | 579 + 237 (layered frames) | 69 (+21 shared with pygame) | **3-D scene animation (mplot3d)**: a branch in every primitive case, ~130 lines est. Layered player, GIF and MP4 writers with one palette. `view_init` from the camera. | 3-D: **nothing** (no example, notebook, tutorial or workbench file animates in 3-D with matplotlib; every `is_3d=True` animation is Meshcat). Layered frames: classroom speed (§1). |
| Meshcat | 947 | 86 | Pipelined ZMQ socket and hand-packed pose messages (~150); one pose per shape (98 commands per frame); page reuse in the flipbook (~70, worth 30% of clip size); polylines as strip meshes with dashes, because WebGL ignores line width (~110); camera eye, orbit from the game's keys, world slide to follow a frame (~80); Colab live iframe; backdrop | Hard: two MPC examples, the UR5 arm, three games, `racecar_toward_mpc`. **Follow, orbit and thick lines are needed** (estimated in §2). **The pipelining is not**: it patches the per-shape design. |
| pygame | 292 | 45 | 800 × 600 window, ESC to quit, outlined boxes (the prototype fills them) | hard: `game_cartpole` |
| Plotly | 633 | 0 | Whole renderer (2-D and 3-D, a figure with frames, an HTML page) | tutorials (`core_09`, twice); workbench, commented lines only |

### 3.9 Meshes and the catalog

- `meshes.py` (328). STL and COLLADA readers are hard (the UR5 game and arm). Decimation, refinement and feature edges (~150) serve the flat renderers' wireframes of the UR5. I did not check whether the UR5 is drawn flat anywhere in the hard set.
- `catalog/` (1,934) holds skins and placement helpers. `racecar_skin_3d` and `offroad_car_skin_3d` are hard; the boat skin is used only by the catalog boat, which no requirement or tutorial runs. These are drawings, and their size is not the question (ROADMAP §5.4). They move to the seven shapes.

---

## 4. The spectrum, module by module

Lines are code lines: today's are measured, the rest are estimates (est.) unless marked measured. "Breaks" lists the files that stop working.

### 4.1 Static plots (today: description and renderers 825; records/show/styles 456; signals 655; phase plane 259; port map 437)

| Point | Lines | Lost | Breaks | Simplicity / readability / modularity / verbs |
| --- | --- | --- | --- | --- |
| **Hard cut** | ~600 est. (prototype 226 measured for signals, phase plane, fields and linear, + 79 records, + additions) | Plotly on static plots; `FigureSpec` and the layer classes; Nyquist and input-output map unless their verbs stay (other areas) | `tutorials/core/09_plots_and_animations.ipynb`, `tutorials/basics/01_minilink.ipynb` (the `renderer="plotly"` cells); teaching `frequency_response` and `sensitivity_functions` only if switched to Plotly; tests (`test_plot_contract.py`, `test_graphics.py`) | 5 / 4 / 4 / 4 |
| **Middle** | ~750 est. | As above, but `plot_trajectory(renderer="plotly")` kept on the live plot's Plotly code (~100), the hover a Colab student gets | `core_09`'s `FigureSpec` cells | 4 / 4 / 4 / 4 |
| **Light trim** | ~2,300 est. | Nothing. Removed: the two Plotly paths for signals (static and live) made one, the three live-plot handles made one, the four-environment table cut to three cases | none | 2 / 3 / 3 / 4 |

### 4.2 Animation core and shapes (today 1,108; prototype 224 measured)

| Point | Lines | Lost | Breaks | Scores |
| --- | --- | --- | --- | --- |
| **Hard cut** | ~235 | `Rod`, `Plane`, `ExtrudedPolygon`, `TorqueArrow`, `CustomLine` as classes (they become shapes and helpers); `HorizonPolyline`, `TrajectoryPolyline`, `SceneHistory` (the MPC overlays build lines); `animate(camera=)`; `sys.render` | every catalog plant page (rewritten onto the shapes); `planning/trajectory_optimization/mpc/viz.py`; the showcase tutorial (`camera=`); workbench `log/2026` entries that import `graphical.animation.primitives` (archived, not requirements) | 5 / 4 / 4 / 4 |
| **Middle** | ~260 | As above, `camera=` kept | catalog pages, `mpc/viz.py` | 4 / 4 / 4 / 4 |
| **Light trim** | ~950 | Today's 12 primitives kept; `points_at(t)` folded into overlays; camera layers 3 and 4 merged | `mpc/viz.py` | 3 / 3 / 3 / 4 |

### 4.3 Renderers (today: matplotlib 816, Meshcat 947, Plotly 633, pygame 292)

| Point | Lines | Lost | Breaks | Scores |
| --- | --- | --- | --- | --- |
| **Hard cut** | ~525 (matplotlib 305 with layering, Meshcat 175, pygame 45) | Plotly animation; 3-D matplotlib animation; Meshcat pipelining and hand packing (replaced by one pose per frame); orbit kept | `core_09` (Plotly animation); nothing else found | 5 / 4 / 4 / 4 |
| **Middle** | ~560 | As above, MP4 save kept | `core_09` | 4 / 4 / 4 / 4 |
| **Light trim** | ~2,500 | Today's four renderers; Meshcat moved to one pose per frame (removing ~150 of patches); 3-D matplotlib dropped (no user) | none | 2 / 3 / 3 / 4 |

### 4.4 Diagrams (today 550; prototype 52 measured)

| Point | Lines | Lost | Breaks | Scores |
| --- | --- | --- | --- | --- |
| **Hard cut** | ~60 | HTML port tables; wires rerouted into nested diagrams; the topology snapshot and the exporter interface | `tests/unittest/test_diagrams.py`, `test_step_discrete.py` (the topology calls) | 5 / 4 / 5 / 4 |
| **Middle** | ~160 | Rerouting and the exporter interface; port tables kept | tests | 4 / 4 / 4 / 4 |
| **Light trim** | ~480 | The exporter interface for one backend | `test_diagrams.py` | 3 / 3 / 3 / 4 |

### 4.5 Live plots (today 211 in `signals/` + 163 + 59 + 48 + 26 elsewhere)

| Point | Lines | Lost | Breaks |
| --- | --- | --- | --- |
| **Hard cut** | ~120 | the polling HTTP server, if the Plotly live plot outside a notebook becomes a page written to disk that refreshes itself (to be tried) | nothing found |
| **Middle** | same | | |
| **Light trim** | ~350 | three handle kinds made one | none |

The overall totals and scores of the three points are in §5. Light trim keeps every feature and removes the duplications named in sections 3 and 6.

---

## 5. Totals

| | Graphics machinery (code) | Catalog skins | Lost |
| --- | --- | --- | --- |
| Today | 7,306 | 1,934 | — |
| Hard cut | ~1,350 (705 measured) | ~1,900 (rewritten) | Plotly static and animated; `FigureSpec`; 3-D matplotlib animation; HTML port tables; `camera=`; `sys.render` |
| Middle | ~1,750 | ~1,900 | Plotly animation; `FigureSpec`; 3-D matplotlib animation |
| Light trim | ~6,500 | 1,934 | 3-D matplotlib animation (no user) |

---

## 6. Your decisions, one at a time, with my pick

1. **The figure description (`FigureSpec`) and Plotly on static plots.**
   - Context: 825 lines, plus description-building in 15 modules of other areas. The hard set never draws a static plot with Plotly.
   - Options: (a) drop both, and plots draw matplotlib directly; (b) drop the description, keep `plot_trajectory(renderer="plotly")` for hover in Colab; (c) keep both.
   - **Pick (a)**, with (b) if you want hover in Colab. A keyword with one accepted value (`renderer="matplotlib"`) can then leave the static verbs too. That is a public name: say whether it stays as a checked keyword.
2. **The Plotly animation renderer** (633 lines; tutorial `core_09` only; workbench only commented). **Pick: drop.**
3. **Plotly for the live signal plot of the games** (hard: two games, the workbench friction prototype). **Pick: keep**, as the live plot's second library, reusing nothing from the static path.
   - The reason, which I could not verify headless: the games already run a pygame window and a Meshcat browser page, and a browser plot avoids a third windowing loop.
   - Option to compare: matplotlib only.
4. **Meshcat sends one pose per frame instead of one per shape.**
   - Measured on the racecar game: 98 → 11 commands and 20 → 2.2 kB per frame.
   - It drops the pipelined socket and the hand-packed messages (~150 lines). Internal only, no public change.
   - **Pick: yes.**
5. **The layered matplotlib frames** (237 lines). They make the notebook player 2.8 to 2.9 times faster (3.7 s against 10.9 s for a 6 s pendulum) and the GIF 1.6 to 1.7 times faster. Machinery, judged on robustness. **Pick: keep**, at every point.
6. **The 3-D matplotlib scene animation** (~130 lines est. in the matplotlib renderer; Plotly's 3-D goes with decision 2).
   - Nothing anywhere uses it.
   - **Pick: drop it.** `is_3d` then means "a surface" on field plots and nothing on `animate`, which is 3-D on Meshcat and flat elsewhere.
   - Whether `animate(is_3d=)` and `game(is_3d=)` stay as accepted keywords is a public name, and yours.
7. **One mechanism for geometry that changes over time.** `HorizonPolyline`, `TrajectoryPolyline` and `SceneHistory` give way to overlays that return plain lines. These are public catalog names, used by `mpc/viz.py`. **Pick: yes.**
8. **Seven shapes instead of twelve primitives.**
   - `Rod`, `Plane`, `ExtrudedPolygon`, `TorqueArrow` and `CustomLine` become shapes or helpers; `Arrow` and `point_pose` stay as names because a course notebook calls them.
   - This meets the glyph/solid renaming planned for the v0.9 freeze. **Pick: decide both together**, on the seven shapes.
9. **The diagram's look.** Choose between HTML port tables with wires rerouted into nested diagrams (today, ~550 lines) and record labels with boundary nodes (~60). Diagrams appear in nearly every course notebook. **Pick: the middle**: keep the port tables (~100) and drop the rerouting and the exporter interface.
10. **`camera=` on `animate`** (showcase tutorial only). **Pick: keep** (two lines).
11. **`sys.render(x, u, t)`** (nothing in the hard set). **Pick: drop**: a one-frame `animate` covers it.

---

## 7. What I could not verify

- **Live plot.** Not prototyped: neither the matplotlib nor the Plotly live plot, nor the Plotly page outside a notebook. The ~120 lines are an estimate.
- **Not run through the prototype:** `game_offroad` (follow camera, terrain mesh, Plotly plot), `game_ur5_setpoint`, `robot_arm_impedance` (COLLADA meshes) and `racecar_kinematic_mppi`. The prototype's Meshcat view has no follow camera or orbit yet. The bridge borrowed today's mesh loader.
- **Looks.** Parity is checked as data, plus a few PNGs looked at by eye: the cart-pole live frame, the cost-to-go and its 3-D surface. Diagrams were compared as node and edge counts and Graphviz sources, not as pictures. The prototype fills a box where pygame today outlines it.
- **Where figures show.** No notebook kernel, Colab, display or window ran here. The prototype's `display()` and the claim that Colab needs no case of its own are unverified. The inventories ran headless too, so their coverage undercounts today's show paths and player.
- **Speed.** One machine, single runs for the script times; the player table is a median of 3, warm. `racecar_dynamic_mpc` ran in 12 to 14 s here against 234 s in the inventory, which ran under tracing and coverage. The two sides shared the run, so the comparison holds.
- **Clip size.** The flipbook page reuse that would bring the prototype's clip to today's 5.75 MB was not built. The 30% is today's measured advantage, not a measured result for the reused version.

---

## 8. Decisions taken during the run

- I did not read DESIGN §7 or `core/facades/` before the design, because they describe today's graphics.
- Figures are compared as data, with the simulated run shared between both sides.
- Images are compared as drawn, clipped to the colour scale. Today keeps raw `J` values beyond `vmax`; the prototype clips them. The colours are the same.
- Today's Meshcat clip is built only when shown or saved, so the runner builds it before comparing. A recording window stands in for the server.
- The games run with `tf` forced to 2.0 s, as the inventory ran them.
- The prototype's animation figure uses today's size and resolution (6 × 4.5 in, 150 dpi), so the player comparison measures the layering and not the pixel count. This machine's matplotlib default is 200 dpi.
- I fixed two prototype bugs the runner found and the notebook display of a Meshcat clip, and added a colour bar to the 3-D surface for parity.
- I added `game_udes_racecar` as a fifth script, to measure live Meshcat traffic.

**Files** (branch `claude/cleanroom-run`, folder `cleanroom/graphics/`): `design.md`, `JOURNAL.md`, `prototype/` (`minigfx/`, `verbs.py`, `bridge.py`), `run_requirements.py`, `measure_players.py`, `count_lines.py`, `results/summary.txt`, `results/players.md`, and the per-script folders of PNGs and Graphviz sources.

