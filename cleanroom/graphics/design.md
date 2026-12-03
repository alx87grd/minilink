# Graphics from scratch: the design

**What it is:** the smallest graphics layer that draws what the hard requirements draw (the 14
scripts of `examples/`, the 20 course notebooks), written before the current code of
`minilink/graphical/` was opened.
**Inputs read:** PLAN.md, the two inventories and `context.md`, the requirement scripts and
notebooks (their drawing calls), CONSTITUTION, RULES (2.4, 2.7, 3.5, 5.25 to 5.27), the plant
pages' drawing hooks (`dynamics/catalog`, outside this area), `core/system.py`,
`core/wiring.py`, `core/trajectory.py`, `core/kinematics.py` (the core side of the contract),
`simulation/realtime/simulator.py` (the realtime runner, which calls a renderer).
**Not read before this file was pushed:** anything under `minilink/graphical/`,
`core/facades/` (the plot verbs' bodies), DESIGN §7, the earlier reviews.

## 1. What the requirements draw

Counted from the inventories (calls the scripts make, with the option values they pass); "hard"
is the 14 scripts and 20 course notebooks, "tutorials" the 18 soft ones.

| Output | Hard calls | Renderers in the hard set | Tutorials add |
| --- | --- | --- | --- |
| Time signals of a run: `plot_trajectory(traj, signals=)` on a system, a diagram, a planner, a comparison | ~60 sites, every script but the games | matplotlib | plotly (`Pendulum.plot_trajectory(renderer="plotly")`) |
| A run animated: `animate(traj, renderer=, is_3d=, overlays=, speed=)`, `animate_modal` | ~40 sites | matplotlib (2-D, default), Meshcat (3-D: both racecar MPC demos, the UR5 arm, `racecar_toward_mpc`) | plotly animation, `camera=` matrix, `.save()` |
| Live view of a realtime run: `RealtimeSimulator(renderer=)`, `sys.game(renderer=, plot=, plot_renderer=)` | the four games | pygame (cart-pole), Meshcat (UR5, racecar, off-road car), plotly for the live signal plot (`plot_renderer="plotly"`, racecar and off-road games) | — |
| The block diagram: `plot_diagram()` | ~35 sites | Graphviz | — |
| Phase plane: `plot_phase_plane(traj, x_axis=, y_axis=, u=)` | 7 | matplotlib | `streamplot=True`, `ax=` |
| Linear analysis: `plot_bode` (`margins=`), `plot_pzmap`, `plot_root_locus`, `plot_step_response` | `pendulum_classical_control`, `siso_transfer_function_analysis`, `numpy_state_space` | matplotlib | `plot_nyquist` |
| A function on a 2-D slice of the state: `plot_cost_to_go` (heatmap, `is_3d=True` surface, `jmax`, `vmin`/`vmax`, `title`, `field=`, a grid's `values`), `plot_control_law` (`x_axis`, `y_axis`, `u_axis`, `bounds`, a run drawn over it), `plot_cost_field`, `plot_region_of_attraction`, the comparison's two | ~50 | matplotlib | — |
| The sweeps of value iteration animated: `animate_cost_to_go`, `animate_control_law` (ruled to stay) | `pendulum_value_iteration.py` | matplotlib | RRT's `animate_search` |
| Curves: `plot_cost` (a run's cost), `plot_learning_curve`, `plot_gain_schedule` | ~15 | matplotlib | `plot_rollout`, `plot_sampled_futures`, `plot_tree` |
| A workspace: `scene.plot`, `track.plot` | `racecar_toward_mpc` | matplotlib | — |
| A record: `.axes`, `.show()`, `show=False`, composition through `ax=` | `racecar_toward_mpc` (scene + track + cost field on one axes, then `ax.plot` and `.show()`), `siso_transfer_function_analysis` (`.axes.set_xlim`, `.show()`), `pendulum_cost_to_go_approximation` (`.axes.plot_wireframe` on a 3-D surface) | matplotlib | `FigureSpec` / `Panel` / `Heatmap` / `Contour` / `Trace` drawn on plotly; `.save()` of plots and animations |
| Skins written by the student: `get_kinematic_geometry` / `get_dynamic_geometry` / `tf` on `ode_simulation` (a `Box`, an `Arrow`, `spring_between`), `skin = lambda sys: {...}` with `Line`, `Point`, `Circle`, `point_pose` on `particle_gymnasium_sb3` | 2 notebooks | matplotlib | — |
| Catalog skins: `racecar_skin_3d` (set by the two racecar examples and the racecar game), the off-road car's 3-D skin, the UR5 meshes, every catalog plant's 2-D page | the 9 plants of the hard set | — | — |

The drawing libraries the hard set needs: **matplotlib** (every static plot and the 2-D
animation), **Meshcat** (3-D, offline and live), **pygame** (one live game), **plotly** (one
job: the live signal plot of two games), **Graphviz** (diagrams). Plotly as a static or animated
renderer appears only in the tutorials (`09_plots_and_animations`, the showcase); workbench
writes `renderer="plotly"` only in commented lines and as `plot_renderer` of the friction game;
the teaching repository never passes it.

## 2. The idea

Graphics is machinery (CONSTITUTION §6, infrastructure exemption): judged on robustness and
maintainability, not on looking like the textbook. What must read like the textbook is the
surface a student touches: the verb on the system (`sys.plot_trajectory()`, `sys.animate()`,
`L.plot_bode()`) and the three drawing hooks on a plant's page (`tf`, the static skin, the
per-frame geometry). Everything else is as small as the five drawing libraries allow.

Three separate pieces, which never import each other:

1. **Figures** (static plots): plain matplotlib, one function per kind of picture, each taking
   arrays and an optional `ax`, returning one record. No figure-description layer: the hard set
   draws static figures on matplotlib alone, and matplotlib's own `Axes` is the composition
   the notebooks use (`scene.plot(...).axes`, `ax.plot_wireframe`).
2. **Scenes** (animation and live view): the system's three hooks turned into a list of posed
   shapes per instant, and one small renderer per library that draws a list of posed shapes.
   The offline `animate` and the realtime runner call the same renderer.
3. **Diagrams**: a Graphviz graph walked from the diagram's blocks and connections.

### 2.1 The record every drawing verb returns

```python
@dataclass
class Figure:
    figure: object      # the matplotlib Figure, a meshcat Visualizer, a graphviz Digraph
    axes: object        # one Axes, or an array of them; None for a scene or a graph
    renderer: str
    def show(self): ...           # display it where the code runs (below)
    def save(self, file_name): ...  # png/pdf/svg (matplotlib), html (meshcat, animations), svg/pdf (graphviz)
```

One class for plots, animations and graphs: what differs is `figure`, and `show`/`save`
dispatch on `renderer`. `show=True` (the default on every verb) calls `show()` before
returning; `show=False` returns the record unshown, which is how a notebook composes:
`p = scene.plot(show=False); track.plot(ax=p.axes); p.show()`.

**Where it shows** is one function, `display(record)`: headless (`MINILINK_HEADLESS=1`) does
nothing; inside IPython it hands the figure to IPython's display (matplotlib inline, an
animation as `to_jshtml`, Meshcat's iframe, Graphviz's SVG) and closes the matplotlib figure so
it is not drawn twice; in a script it calls `plt.show()` (blocking, the student's habit) or
opens the Meshcat page / the Graphviz PDF. No table of environments beyond those three.

### 2.2 Figures

Shared plumbing, ~40 lines, `graphical/figures.py`:

```python
def axes_of(ax=None, *, rows=1, is_3d=False, figsize=None, sharex=True):
    """The axes to draw on: the given one, or a new figure's."""
def finish(fig, axes, *, show=True) -> Figure:
    """Grid, tight layout, the record, shown when asked."""
```

One module per kind of picture, each a handful of functions on arrays:

| Module | Draws | Callers (the verb stays where its computation lives) |
| --- | --- | --- |
| `signals.py` | stacked time plots of named channels (label and unit per row, `[unit]` added), several runs overlaid | `plot_trajectory` on a system, planner, solution, comparison; `plot_cost`, `plot_learning_curve`, `plot_gain_schedule` |
| `phase_plane.py` | the vector field `f(x, u)` on two state axes (quiver, or `streamplot=True`), runs drawn over it | `plot_phase_plane` |
| `fields.py` | a scalar on a 2-D grid: heatmap with a colour bar, or a 3-D surface (`is_3d`), clipped at `vmin`/`vmax`/`jmax`; a level set as a contour; the sequence of such grids animated (`animate_grid`) | `plot_cost_to_go`, `plot_control_law`, `plot_cost_field`, `plot_region_of_attraction`, `animate_cost_to_go`, `animate_control_law`, the comparison's two |
| `linear.py` | Bode (two stacked axes, margins marked), pole-zero map, root locus, step response, Nyquist | the analysis verbs `plot_bode`, `plot_pzmap`, `plot_root_locus`, `plot_step_response`, `plot_nyquist` |

The computation stays with its tool: `plot_bode` calls `bode()` then `linear.draw_bode(w, mag,
phase, margins)`; `plot_cost_to_go` samples its field on the grid then calls
`fields.draw_heatmap`. A drawing function never reaches back into a system, a planner or a
field: arrays in, axes out. Which channel a name such as `"plant:x"` or `"controller:u"` or
`"speed"` means is the trajectory's business (`traj.of(role)`, `traj.signal(name)`, the
system's port labels), resolved by the verb before the drawing function is called.

**Options, and why each exists.** `ax=` (composition, hard: three notebooks); `show=`
(hard); `is_3d=` on fields (hard: every value-iteration notebook); `x_axis`, `y_axis`,
`u_axis`, `bounds` (hard: which slice); `vmin`, `vmax`, `jmax` (hard: the cost-to-go of an
infeasible region is huge); `title` (hard); `figsize` (cheap, one keyword passed to
matplotlib). Nothing else: no colour, line-style or layout keyword. A student who wants one
writes on `record.axes`.

**`renderer=` on a static plot** accepts `"matplotlib"` alone in the hard cut. The
middle point adds `"plotly"` on `plot_trajectory` only (§4).

### 2.3 Scenes: what a system looks like, frame by frame

The plant side of the contract is today's three hooks (core's, not this area's):

```python
sys.get_kinematic_geometry()        -> {frame: [shape, ...]}   # the static skin, drawn once
sys.tf(x, u, t)                     -> {frame: 4x4 pose}       # forward kinematics
sys.get_dynamic_geometry(x, u, t)   -> {frame: [shape, ...]}   # rebuilt each instant (forces, springs)
```

`"world"` is the identity frame. A diagram composes the three over its blocks under each block's
id (compositional closure: graphics only ever sees one system). A skin swap is
`sys.skin = racecar_skin_3d` (a function of the system returning the static dict).

**The shapes, seven, all data** (`graphical/shapes.py`), each defined in its frame's
coordinates, with `color` and `alpha`:

| Shape | Fields | 2-D drawing (projection on the camera's two axes) | 3-D drawing (Meshcat) |
| --- | --- | --- | --- |
| `Line` | `points` (k×2 or k×3), `width`, `closed` | polyline | line strip |
| `Circle` | `radius`, `center`, `fill` | disc or ring | flat cylinder |
| `Box` | `size` (3), `center` | filled outline of the projected box | box |
| `Sphere` | `radius`, `center` | disc | sphere |
| `Cylinder` | `radius`, `length`, `center`, axis along z of the frame | filled outline of its projection | cylinder |
| `Mesh` | `vertices` (k×3), `faces` (f×3) | filled outline of its projection (convex hull) | triangle mesh |
| `Point` | `position`, `size` in pixels | marker | small sphere |

Everything else a skin draws is a function that returns these: `arrow(base, vector, scale)` and
`torque_arc(angle, radius)` and `spring_between(p0, p1)` return a `Line`; `extruded(polygon,
height)` returns a `Mesh`; a mesh file loads to a `Mesh`. A shape is never a renderer object and
holds no drawing code but its outline: `shape.outline()` → the points of its silhouette in its
frame (k×3), the one method the flat renderers need. The renderers own the rest.

**The camera**, read from the animated system (core keeps the attributes): `camera_plot_axes`
(the two world axes of a flat drawing), `camera_scale` (half-width in metres; `None` fits the
whole run), `camera_target` (centre), `camera_follow_frame` (a frame the view tracks). Auto-fit
is one function: the box of every posed outline over every instant, padded by a tenth.

**The frames of a run**, `graphical/scene.py`, ~60 lines:

```python
def frames_of(sys, traj, *, overlays=(), stride=None):
    """One instant per drawn frame: the poses, the per-frame shapes, the overlays' shapes."""
```

returns a list of `(t, poses, dynamic)` with `dynamic` a list of `(shape, pose)`; the static
skin is read once. A run longer than the playback's frame budget is decimated to ~30 frames per
simulated second at `speed=1`. Overlays (a track's corridor, the obstacles, the MPC's predicted
path, the trail of past positions) follow one protocol, the same two hooks a plant has, in the
world frame:

```python
class Overlay:                                   # a protocol, not a base class
    def static(self) -> list[shape]: ...         # drawn once
    def at(self, t) -> list[shape]: ...          # drawn at instant t
```

### 2.4 Renderers: one module per library, one interface

```python
class View:                                      # matplotlib, meshcat, pygame
    def __init__(self, static, camera, *, is_3d=False): ...   # static: [(shape, frame)]
    def draw(self, t, poses, dynamic): ...                     # one instant
    def close(self) -> Figure: ...
```

- **matplotlib** (`renderers/mpl.py`): flat; static shapes become artists once, `draw` moves
  their points (the pose applied to the outline, projected on `camera_plot_axes`) and redraws
  the per-frame ones. Offline: `FuncAnimation` calling `draw` per frame, shown as
  `to_jshtml` in a notebook, a window in a script. Live (`renderer="matplotlib"` in the
  realtime runner): `draw` then `plt.pause`.
- **Meshcat** (`renderers/meshcat.py`): 3-D; each static shape is sent once under
  `/<frame>/<i>`, `draw` sets each frame's transform. Offline: the same `draw` recorded into a
  Meshcat animation clip (`anim.at_frame(vis, k)`), per-frame shapes created hidden once per
  frame and made visible on their frame only (a flipbook). Live: `draw` on the live viewer.
- **pygame** (`renderers/pygame.py`): flat, live only (the one hard use is a game); the same
  projected outlines as matplotlib, filled polygons and lines on a surface, scaled by the camera.

`animate(sys, traj, renderer=, is_3d=, overlays=, speed=, show=)` is ~25 lines: `frames_of`,
the renderer's `View`, its offline player, the record. `renderer=` picks a module by name from a
literal dict of three; an unknown name is refused with the three it accepts. No registry, no
capability flags: a renderer that cannot do something (pygame offline) raises with the
alternative.

### 2.5 The live signal plot

The realtime runner's `plot=("slip", "grip")` opens a rolling window of named outputs:
`graphical/live_plot.py`, one class per library with `open(labels)`, `append(t, values)`,
`close()`: matplotlib (interactive axes, `set_data` and `pause`) and plotly (a `FigureWidget`
in a notebook, else a local page refreshed from a small JSON endpoint). Plotly earns its
place here only: two games pass it.

### 2.6 Diagrams

`graphical/diagram.py`, ~120 lines: walk `sys.subsystems` and the connections, one node per
block (its display name, its ports as record fields), one edge per connection labelled by the
port, the diagram's own inputs and outputs as plain nodes, a nested diagram as a cluster when
`expand=True`. A summing junction is drawn as a circle (`Sum` and `Error` blocks, recognized by
a `diagram_shape = "circle"` attribute on the block class, so graphics imports no block).
Returns the `Figure` record with the `Digraph`.

## 3. Package layout and size

```
graphical/
  __init__.py      the shapes and Figure exported
  figures.py       Figure, display, axes_of, finish                ~90
  signals.py       time plots                                       ~90
  phase_plane.py   vector field and runs                            ~70
  fields.py        heatmap, surface, contour, grid animation       ~110
  linear.py        bode, pzmap, root locus, step, nyquist          ~120
  shapes.py        seven shapes and the skin helpers               ~170
  scene.py         frames_of, camera fit, Overlay protocol          ~90
  animation.py     animate(), the renderer dict                     ~40
  renderers/mpl.py      flat view, offline and live                ~120
  renderers/meshcat.py  3-D view, clip and live                    ~140
  renderers/pygame.py   flat live view                              ~90
  live_plot.py     rolling plot, matplotlib and plotly             ~120
  diagram.py       Graphviz                                        ~120
  skins/           catalog skins (racecar 3-D, cars, UR5 meshes): data, judged on robustness
```

About 1 400 lines of machinery (estimated, to be measured on the prototype), plus the catalog
skins, which are drawings and are counted apart.

## 4. The options that are not in the hard cut, and what each would cost

| Feature | Who needs it | Hard cut | Middle | Light trim |
| --- | --- | --- | --- | --- |
| A figure description drawn by two libraries (`FigureSpec`, `draw`) | tutorial `09_plots_and_animations` | gone | gone | kept |
| Plotly static plots | tutorials (`plot_trajectory(renderer="plotly")`) | gone | `plot_trajectory` only, reusing the live plot's plotly code | every plot |
| Plotly animation | tutorials (`Pendulum.animate(renderer="plotly")` twice) | gone | gone | kept |
| `.save()` on plots and animations | tutorial 09 | kept (a few lines on `Figure`) | kept | kept |
| Nyquist, input-output map, sampled futures, RRT tree and search animation, `plot_rollout` | tutorials | the drawing functions they need are the ones above (a curve, a heatmap): kept if their verbs stay (other areas) | | |
| `camera=` (a 4×4 view matrix) on Meshcat | showcase tutorial | gone | kept (two lines) | kept |
| pygame offline playback | nothing | gone | gone | ? |

## 5. Questions this design leaves to the comparison

- Whether two static hooks (`get_kinematic_geometry` and `skin`) both earn their place: the
  hard set uses both (`car.skin = racecar_skin_3d`; plants override the method; the course
  notebook monkey-patches the method). A fresh design has one; that is core's name to keep or
  drop, noted for the core reviewers.
- Whether `camera_priority` (a tie-break between blocks of a diagram) is needed once a diagram
  takes its camera from the block that sets one.
- Whether the plotly live page needs a server, or a notebook widget and a script fallback to
  matplotlib would do.
