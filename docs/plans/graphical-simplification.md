# The graphics package: a plan to simplify and consolidate

Scope: `minilink/graphical/` (13,859 lines, 53 files). The bar: every feature a demo uses
stays. "Demo" means `examples/`, `tutorials/`, `docs/make_assets.py` and the teaching
repository's notebooks and scripts. Rendering may change in small visible ways; each such
change is listed with its reason. Code style and naming are not reviewed.

How the evidence was gathered:

- **Callers by name.** Every function, class and method of the package was counted by name in
  the package, the rest of the library, `examples/`, `tutorials/`, `docs/`, `tests/` and the
  teaching repository (notebooks read as their code cells).
- **Demos traced.** 107 demos were run headless under a tracer that records every function of
  the package that starts: 11 examples, the 18 tutorials, 78 teaching files. Every animation
  each demo returned was then built, so the renderers' drawing code ran even though nothing was
  shown. Not traced: the four `examples/game_mode/` scripts (interactive), `docs/make_assets.py`
  (it writes into the repository; read instead), and three teaching reinforcement-learning
  notebooks that did not finish. So live scenes, windows, pygame and the Plotly live plot are
  blind spots of the trace; their users were established by reading.
- **Result.** Demos enter functions holding 8,361 of the package's 10,721 function lines
  (78 %). Of the 2,360 lines never entered, about 1,000 are the blind spots above, which the
  game demos and real windows do use.

Three decisions are taken as given and nothing here reopens them: Plotly stays in its three
pieces (figure renderer, animation renderer, live signal plot); pygame stays as the games'
default renderer; Meshcat stays as the 3-D viewer.

## 1. The package in one table

| Area | Files | Lines | What it does | Who uses it |
| --- | --- | ---: | --- | --- |
| Figure description | `figure.py` | 298 | `FigureSpec`, `Panel`, seven layer kinds, `draw` | about 25 library modules build one; tutorial 09 builds one by hand |
| Figure renderers | `figure_renderers/matplotlib.py`, `plotly.py` | 898 | draw a description | every `plot_*`; Plotly: tutorials 01 and 09, and the `RENDERER` switch of two teaching notebooks |
| Records and the show step | `common/` (7 files) | 785 | `PlotResult`, `AnimationResult`, where a figure shows, styles, labels | every plot and animation |
| Time signals | `signals/` (4 files) | 960 | `plot_trajectory`'s figure; the live signal plot on matplotlib and on Plotly | `plot_trajectory`: 154 demo calls; live plot: the games |
| Phase plane | `phase_plane/` | 369 | vector field and trajectory on two state axes | 12 demo calls |
| Port map | `port_map.py` | 651 | `plot_control_law` and `plot_input_output_map` on a block | 40 and 1 demo calls |
| Control style, colormaps, live line plot | `control/style.py`, `colormaps.py`, `live_plots.py` | 152 | shared constants; the search planners' live redraw | Bode, root locus, pole-zero, Nyquist, step plots; RRT live plot |
| Diagrams | `diagrams/` (3 files) | 870 | a system's topology, Graphviz export, the block picture | `plot_diagram`: 74 demo calls; `get_diagram`: `make_assets.py` |
| Animation core | `animator.py`, `camera.py`, `drawables.py`, `primitives.py`, `visualization.py`, `timing.py`, `renderer.py`, the two figure animations | 2,074 | frames resolved to a draw list; primitives; overlays; camera; the renderer interface | `animate`: 121 demo calls; `render`: 3; `animate_modal`: 4 |
| Matplotlib animation | `matplotlib_renderer.py`, `matplotlib_frames.py` | 1,078 | clips, GIF and player, live scene, layered frames | the default: 52 traced demos built a matplotlib clip |
| Meshcat animation | `meshcat_renderer.py` | 1,263 | 3-D viewer: keyframed clips, live frames, `.html` pages | 7 examples, 3 tutorials, `make_assets.py`, 14 teaching files |
| Plotly animation | `plotly_renderer.py` | 741 | a figure with frames and a play control | tutorials 01 and 09, each one flat pendulum clip |
| Pygame animation | `pygame_renderer.py` | 326 | a live window | `game_cartpole.py`; the default of `game()` |
| Skins and shapes | `catalog/` (6 files) | 2,749 | the racecar (1,330), two 3-D cars (639), generic skins, shape helpers | racecar skins: 3 examples, 1 tutorial, `make_assets.py`, 8 teaching files; 3-D cars: 1 example, 2 teaching files |
| Mesh tools | `meshes.py` | 613 | `TriangleMesh`, STL and Collada readers, mesh builders | the racecar and car skins only |

## 2. The verdict

The static-plot half of the package is already at its consolidated shape: one description, two
renderers that draw it, one record, and its builders run almost entirely in the demos (the
matplotlib figure renderer and the port map at 100 % of their function lines, topology 98 %,
phase plane 97 %, signals 94 %). The structure that can go is in the animation half and in
leftovers: four renderers each carry their own per-primitive ladder with the same geometry
copied in, one planner has a second mechanism for geometry that changes in time, and about 350
lines have no caller outside tests. Without any maintainer decision, about 1,100 to 1,300 lines
(8 to 9 % of the package) can be removed with no demo feature lost; the decisions listed in
section 6 could add about 300 more. The package does not hide a much larger saving: a fifth of
it is the look of the cars (content, not structure), and Meshcat, Plotly and the layered
matplotlib frames are each large for a measured or ruled reason. Confidence is high on the dead
code (every item checked by name across all six sources) and medium on the renderer merge,
whose size is an estimate from the code as read, not from a prototype.

## 3. The opportunities, ranked by gain against risk

### 3.1 Code with no caller (about 350 lines, no risk)

| What | Where | Lines | Callers |
| --- | --- | ---: | --- |
| The Collada reader (`load_collada`, `collada_mesh`) | `meshes.py` | 137 | none |
| Mesh decimation and refinement (`simplify`, `TriangleMesh.simplified` and its cache, `refine`, `split_by_radius`) | `meshes.py` | 95 | none |
| `frame_axes_skin` | `catalog/racecar_skin.py` | 15 | none |
| `bounding_radius`; `spring_line` (the twin of `spring_between`, which the plants and the course use) | `animation/primitives.py` | 31 | tests |
| `signal_stack_figsize` (the twin of `trajectory_stack_figsize`) | `common/matplotlib_style.py` | 11 | tests |
| `camera_eye_position`, `MeshcatCanvas.ensure_objects` | `meshcat_renderer.py` | 13 | tests |
| The flat-line branch of `MeshcatCanvas.set_geometry`: the renderer always builds its canvas with `is_3d=True` | `meshcat_renderer.py` | about 25 | tests |
| `get_system_block_html` | `diagrams/dot.py` | 10 | tests |

- **Demos to run after:** `examples/racecar_dynamic_mpc.py` and the teaching
  `vehicles/formula_car_3d.py` (every mesh path), `examples/robot_arm_impedance.py`, any
  `plot_diagram` call.
- **Visible change:** none.
- **Risk:** none for a demo. The tests that pin these helpers go with them.

### 3.2 One mechanism for geometry that changes in time (about 120 lines, low risk)

Two mechanisms exist. The general one is the overlay: an object with `tf(t)`,
`get_kinematic_geometry()` and `get_dynamic_geometry(t)`, which the track corridor and the
sampled-futures fan already are. The older one is a pair of pseudo-primitives,
`HorizonPolyline` and `TrajectoryPolyline`, that no renderer can draw: they exist to be wrapped
by `SceneHistory`, which asks each for `points_at(t)` and turns the answer into a plain line.
`CustomLine`, `Arrow` and `TorqueArrow` carry a `points_at` too, for that wrapper alone.

- **Consolidate to:** one overlay, beside its single caller (the MPC visualisation module,
  `planning/trajectory_optimization/mpc/viz.py`), whose `get_dynamic_geometry(t)` returns the
  horizon and the trail as plain lines.
- **Goes:** the two classes (105 lines), `SceneHistory` (49), the five `points_at`,
  `xy_polyline`, and three names of the catalog's import table.
- **Callers checked:** no demo names any of them; the only library caller is that module.
- **Demos to run after:** `examples/racecar_dynamic_mpc.py`,
  `examples/racecar_kinematic_mppi.py`, tutorial `advanced/03_mpc_and_mppi`, the teaching
  `mpc/` folder (seven scripts and `racecar_lqr_to_mpc.ipynb`).
- **Visible change:** none intended; the horizon and trail are the same lines.
- **Risk:** low. Three importable names leave `minilink.graphical.catalog`, so it is a
  public-name removal to confirm.

### 3.3 One outline per primitive, shared by the flat renderers (about 500 lines, medium risk)

The largest duplication in the package. Each flat renderer holds an `isinstance` ladder over
the eleven primitive classes, and each rung recomputes the same local geometry before handing
it to its drawing call:

| Ladder | Where | Lines |
| --- | --- | ---: |
| `MatplotlibCanvas.draw_primitive` (each rung written twice, flat and 3-D axes) | `matplotlib_renderer.py` | 328 |
| `PygameCanvas.draw_primitive` | `pygame_renderer.py` | 176 |
| `PlotlyRenderer._trace_for_primitive` and its six geometry helpers | `plotly_renderer.py` | 208 |
| `bounding_points` (the camera's auto-fit) | `primitives.py` | 70 |

The box's eight corners and twelve edges are written four times, the circle's rim three times,
the rod's two ends four times, the plane's trace twice, the lifting of points to homogeneous
coordinates in every rung.

- **Consolidate to:** one function beside the primitives that returns a primitive's outline in
  its own frame, as a short list of polylines plus what cannot be a polyline (a marker for
  `Point`, a filled disc for `Sphere` and a filled `Circle`). Each flat renderer then
  transforms the points once and draws polylines, with one special case for the disc and one
  for the marker; the auto-fit bounds the same points.
- **Estimated size after:** about 280 lines in place of 782. The pygame renderer drops to about
  150 lines in all, which is the right size for a renderer one demo selects.
- **Meshcat is not part of this:** it maps primitives to solids, a different job.
- **Demos to run after:** flat matplotlib clips with a varied draw list
  (`examples/cartpole_lqg.py`, `examples/cartpole_swingup_trajopt.py`, the teaching
  `dynamics/ode_simulation.ipynb`, which builds its own plant from `Circle`, `Line`, `Point`,
  `Arrow`, `Box` and a spring, and `mpc/racecar_lqr_to_mpc.ipynb` for the racecar's top view);
  Plotly clips (tutorials `basics/01` and `core/09`); pygame (`examples/game_mode/game_cartpole.py`);
  the catalog's kinematic pictures (`tests/demo_checks/run_graphics_visual_check.py`).
- **Visible changes, each a case where the renderers disagree and one rule replaces three:**
  - *Line width of boxes, extruded polygons and planes on matplotlib.* Matplotlib draws them at
    a fixed 1.5 or 2.0 and ignores the primitive's `linewidth`; pygame and Plotly read it. One
    rule (the primitive's width, with a floor) may thin or thicken box edges slightly.
    Acceptable: the primitive's own attribute is the honest source.
  - *A plane on a flat Plotly view.* Matplotlib and pygame draw the plane's trace in the view,
    a line; Plotly draws a square outline. One rule makes Plotly draw the line. Acceptable: no
    demo draws a plane on Plotly, and the line is what the default renderer shows.
  - *A sphere on Plotly 3-D axes.* Plotly draws a screen-sized marker, matplotlib three great
    circles at the true radius. One rule gives Plotly the circles. Acceptable: no demo animates
    in 3-D on Plotly, and a true radius is more correct.
  - *The torque arrow's head on flat matplotlib.* It is drawn as its own solid line so a dashed
    arc keeps a crisp head. The shared outline can return the arc and the head as two
    polylines, which keeps it.
- **Risk:** medium. Geometry is easy to get subtly wrong (a corner order, a 2-D point lifted
  to 3-D), and figures have no seeded baseline: the check is by eye on the demos above.

### 3.4 The Meshcat renderer's internal repetition (about 150 lines, low risk)

Meshcat stays and its speed work stays (section 4). Two pieces inside it are repetition:

- **`MeshcatCanvas._primitive_key` (82 lines):** a second ladder over the primitive classes
  that lists, by hand, each class's attributes to decide when a shape must be rebuilt. One
  generic key (the class name and the primitive's own attributes, arrays as bytes) replaces it
  and cannot fall out of step when a primitive gains an attribute.
- **`MeshcatCanvas.set_geometry` (151 lines):** eight copies of the same "mesh with a Lambert
  material, transparent below full opacity" block around eight one-line geometries. One helper
  for the material leaves a table of geometries.
- **Demos to run after:** every Meshcat demo class once: `examples/robot_arm_impedance.py`
  (arm), `examples/racecar_dynamic_mpc.py` (meshes, overlays, changing lines), the teaching
  `vehicles/offroad_car_3d.py` (terrain), `examples/game_mode/game_udes_racecar.py` (live
  frames), tutorial 09 (the saved page).
- **Visible change:** none intended. A generic key may rebuild a shape in a case the hand-made
  key skipped (an attribute it did not list), which only costs time.
- **Risk:** low for looks, some for speed: time a live racecar frame before and after
  (alternating, repeated), since the key is on the per-frame path.

### 3.5 Smaller merges (about 100 lines, low risk)

- **`Animator.render_frame` (44 lines)** repeats `animate_simulation` for a one-sample
  trajectory. `sys.render(x, u, t)` stays (`make_assets.py` and one teaching file use it) and
  becomes a one-frame animation. Visible change: the still's title drops its time stamp unless
  `render` passes it.
- **Three doors to the same primitives.** The classes live in `animation/primitives.py`;
  `catalog/shapes.py` re-imports and re-lists them (27 library imports go to the first, 9 to
  the second); `catalog/__init__.py` holds a third table; `animation/camera.py` re-exports
  `camera_matrix` from the primitives for that table. The catalog table can point at the
  defining modules, and `shapes.py` keeps only what it defines (the placement helpers).
- **The diagram exporter interface** (`diagrams/export.py`: a base class, a resolver, a
  duck-type check, and the `GraphvizTopologyExporter` wrapper in `dot.py`): one backend exists
  and only a test passes another. See question 6.5.

### 3.6 Unused by every demo, but a feature: the maintainer's calls (about 300 lines)

These are not dead code: a library path or a test reaches them. They are listed with their
evidence in section 6.

## 4. What should stay as it is

- **The figure description and its two renderers.** It is the one way to describe a static
  figure, every plot builds it, and its matplotlib renderer runs in full in the demos. The
  Plotly renderer has to redraw each layer kind; that is the price of the second library, not
  duplication to merge.
- **The records and the show step** (`common/`). Half of it does not run headless by design:
  it is the table of where a figure shows in a script, a notebook, Colab and a window, with its
  own tests. It was settled as a contract and is small.
- **Time signals, phase plane, port map, control style.** One builder each, all run by demos.
  The static and the live signal plot already share one description (`signal_figure`).
- **The layered matplotlib frames** (`matplotlib_frames.py`, 375 lines, 100 % run). Their
  commits record a measured gain on the clip, the player and the live scene, and they are why a
  GIF keeps one palette. Not re-measured here.
- **Meshcat's pipelined socket, hand-packed poses and flipbook pages.** Each was added for a
  frame time its commit measured on the racecar; the games depend on them. Not re-measured here.
- **The Plotly live signal plot and its polling page.** It is the games' live plot, kept by
  ruling because the matplotlib redraw does not fit in a frame.
- **The topology snapshot** (`diagrams/topology.py`). It looks like an intermediate layer for
  several exporters, but the nested-diagram expansion and the rerouting of boundary wires work
  on it, and 98 % of it runs. Only the exporter interface around it is a candidate.
- **The small pieces:** the two figure animations and the live line plot (`animate_lines`,
  `animate_heatmap`, `redraw_lines`: they animate a figure, not a scene), the camera, the
  timing, the draw-list flattening, the scene overlay. Small, and run by the demos.
- **The content of the skins.** The racecar look and the two 3-D cars are 1,970 lines of
  drawing, used by 16 demo files, and 84 % and 100 % run. They are large because the look is
  detailed. Shrinking them is a decision about the look, not a consolidation.

Already planned elsewhere and not repeated here: the planners' plot builders written twice
and `plot_control_law` defined three times (the plotting lane's open rows in the workboard);
the Plotly defects on a hand-built figure; the show-step rows.

## 5. A suggested order of work

Each step ships alone and leaves every demo working.

1. **The code with no caller** (3.1). No visible change.
2. **One mechanism for changing geometry, and the Meshcat repetition** (3.2, 3.4). No visible
   change intended; a live-frame timing before and after.
3. **One outline per primitive for the flat renderers** (3.3), with the smaller merges (3.5).
   The step with visible changes; each is listed in 3.3 and checked by eye.
4. **The maintainer's calls** (section 6), each its own small change once answered.

The demos to run after a step are listed with its opportunity in section 3.
After every step: the package's unit tests, the demo sweep, the notebook checks.

## 6. Open questions for the maintainer

1. **The racecar's scene** (`track_scene`, `track_lines`, floor tiles, wall panels, the painted
   line; about 190 lines of `racecar_skin.py`). It draws only when a plant sets `scene_bounds`.
   The three demos that set it use the formula and off-road cars, whose ground is drawn by
   another function; no demo sets it on the racecar, and no traced demo entered the code. Is
   the lab floor planned for a demo, or can it go?
2. **3-D axes on the flat renderers** (`animate(is_3d=True)` on matplotlib, Plotly, pygame).
   Every demo that passes `is_3d=True` to an animation also passes `renderer="meshcat"`, where
   the argument has no effect; the only caller on matplotlib is the `__main__` block of the
   catalog's cart-pole module. After step 3 the flat 3-D mode is cheap to keep (about 60 lines
   across the three renderers). The real question is the keyword: keep `is_3d` on `animate`,
   `render` and `game`, or retire it for scenes and let the renderer decide?
3. **Field layers on Plotly** (`Surface`, the vector field, the direction arrows; about 60
   lines of `figure_renderers/plotly.py`). No demo draws them with Plotly; tutorial 09 draws a
   heatmap and a contour, and the teaching `RENDERER` switch covers line plots. Keeping them
   follows the rule that Plotly draws every description as closely as it can; removing them
   makes a 3-D cost-to-go or a phase plane refuse `renderer="plotly"`. Recommended: keep.
4. **The Collada reader** (137 lines, no caller, no test). Was it kept for importing a robot's
   meshes later? If so it wants a caller or a test; otherwise it goes in step 1.
5. **The diagram exporter interface.** `export_diagram_topology(backend=...)` accepts any
   object with an `export` method; only a test passes one. Is a second diagram format planned?
   If not, the interface reduces to the Graphviz function (about 45 lines).
6. **Skins of plants no demo uses.** `plane_skin_3d` and its airframe (142 lines), the plain
   `car_skin_3d` (87) and `ground_plane`, `segment_pose_2d`, `vehicle_body`, `wheel_box` never
   ran in a demo; each is reached from a catalog plant. They should follow the decision on
   which plants stay supported, not be decided here.
7. **The three importable names of 3.2** (`HorizonPolyline`, `TrajectoryPolyline`,
   `SceneHistory`) leave `minilink.graphical.catalog`: confirm the removal.
