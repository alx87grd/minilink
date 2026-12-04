"""Meshcat: a 3-D view; offline a keyframed clip, live a transform per frame and instant."""

import numpy as np

from ..figures import Figure, display


class View:
    def __init__(self, static, camera, *, vis=None, title=None):
        # Lazy import: the drawing library loads with the first view
        import meshcat

        self.vis = vis if vis is not None else meshcat.Visualizer()
        self.vis.delete()
        self.camera = camera
        self.frames = sorted({frame for _, frame in static})
        for i, (shape, frame) in enumerate(static):
            node = self.vis["scene"][key(frame)][str(i)]
            set_shape(node, shape)
        self.n_dynamic = 0

    def draw(self, inst, vis=None, k=None):
        """One instant: each frame's transform; the per-instant shapes under their own node."""
        vis = self.vis if vis is None else vis
        for frame in self.frames:
            vis["scene"][key(frame)].set_transform(inst.poses[frame])
        if k is None:
            # Live: the per-instant shapes replaced in place
            self.vis["dynamic"].delete()
            for i, (shape, pose) in enumerate(inst.dynamic):
                set_shape(self.vis["dynamic"][str(i)], shape, pose)

    def live(self, inst):
        """One live frame: its poses sent back to back on the pipelined window, then flushed."""
        # Borrowed: today's pipelined window (round 2 keeps it, graphics 4)
        from minilink.graphical.animation.renderers.meshcat_renderer import (
            flush_commands,
            pipelined,
        )

        if not getattr(self, "pipelined", False):
            self.vis, self.pipelined = pipelined(self.vis), True
        self.draw(inst)
        flush_commands(self.vis)
        return {}

    def orbit_camera(self, d_az, d_el):
        pass

    def close(self):
        return Figure(self.vis, None, renderer="meshcat")


def play(view, frames, *, show=True):
    """A clip of the instants: frame transforms keyed per frame, the per-instant shapes a flipbook."""
    from meshcat.animation import Animation

    vis = view.vis
    anim = Animation(default_framerate=30)

    # The flipbook: each instant's shapes created once, hidden, shown on their own frame
    for k, inst in enumerate(frames):
        for i, (shape, pose) in enumerate(inst.dynamic):
            node = vis["dynamic"][str(k)][str(i)]
            set_shape(node, shape, pose)
        vis["dynamic"][str(k)].set_property("visible", False)

    for k, inst in enumerate(frames):
        with anim.at_frame(vis, k) as frame_vis:
            view.draw(inst, frame_vis, k)
            if inst.dynamic:
                frame_vis["dynamic"][str(k)].set_property("visible", "boolean", True)
            if k > 0 and frames[k - 1].dynamic:
                frame_vis["dynamic"][str(k - 1)].set_property("visible", "boolean", False)
    vis.set_animation(anim, play=True)

    record = Figure(vis, None, renderer="meshcat")
    if show:
        display(record)

    return record


def set_shape(node, shape, pose=None):
    """One shape as a Meshcat object, at its pose within the frame."""
    import meshcat.geometry as g

    material = g.MeshLambertMaterial(color=hex_of(shape.color), opacity=shape.alpha,
                                     transparent=shape.alpha < 1.0)
    offset = shape.pose if pose is None else pose @ shape.pose
    name = type(shape).__name__

    if name == "Line" or (name == "Circle" and shape.kind == "line"):
        points = shape.outline().T.astype(np.float32)
        node.set_object(g.Line(g.PointsGeometry(points),
                               g.LineBasicMaterial(color=hex_of(shape.color),
                                                   linewidth=getattr(shape, "width", 1.0))))
    elif name == "Point":
        node.set_object(g.Sphere(0.01 * shape.size), material)
        offset = offset @ translation(shape.outline()[0])
    elif name in ("Sphere", "Circle"):
        node.set_object(g.Sphere(shape.radius), material)
        offset = offset @ translation(shape.center)
    elif name == "Box":
        node.set_object(g.Box(list(np.asarray(shape.size, float))), material)
        offset = offset @ translation(shape.center)
    elif name == "Cylinder":
        node.set_object(g.Cylinder(shape.length, shape.radius), material)
        offset = offset @ Y_TO_Z
    else:  # Mesh
        node.set_object(g.TriangularMeshGeometry(np.asarray(shape.vertices, float),
                                                 np.asarray(shape.faces, np.uint32)), material)
    node.set_transform(offset)


def key(frame):
    return frame.replace(":", "_").replace("/", "_")


def translation(p):
    T = np.eye(4)
    T[:3, 3] = np.asarray(p, float).reshape(-1)[:3] if len(np.ravel(p)) >= 3 else np.r_[p, 0.0]
    return T


def hex_of(color):
    from matplotlib.colors import to_hex

    return int(to_hex(color)[1:], 16)


# Meshcat's cylinder lies along y; ours along z
Y_TO_Z = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)
