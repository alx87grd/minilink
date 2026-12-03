"""The pendulum's and the cart-pole's looks, drawn with the seven shapes.

Today these sit on the plant pages (``get_kinematic_geometry``, ``get_dynamic_geometry``
and three helpers in ``pendulum.py``), built from today's primitive classes. Here the same
drawing is written on round 1's seven shapes (``cleanroom/graphics/prototype/minigfx``),
with the three helpers a skin needs and round 1 lacks or draws differently:

- ``rod``: a ``Cylinder`` along −y from the frame's origin (round 2's amendment);
- ``ground_line``: a dashed backdrop line (round 1 kept the name, check-2);
- ``torque_arc``: the arc with its chevron (round 1's helper draws the arc only).

The frames (``tf``) stay on the plant pages, unchanged: they are the model's equations.
"""

import numpy as np
from minigfx.shapes import Box, Circle, Cylinder, Line, arrow

from minilink.core.kinematics import SE2

###############################################################################
# The helpers a skin needs
###############################################################################


def rod(length, radius, **style):
    """A rod of ``length`` along −y from the frame's origin: a cylinder."""
    pose = np.array([[1.0, 0, 0, 0], [0, 0, 1, -length / 2], [0, -1, 0, 0], [0, 0, 0, 1]])
    return Cylinder(radius=radius, length=length, pose=pose, **style)


def ground_line(length, y=0.0):
    """The dashed ground, a backdrop the camera does not fit."""
    points = [[-0.5 * length, y, 0.0], [0.5 * length, y, 0.0]]
    return Line(points=np.array(points), color="black", style="--", fit=False)


def torque_arc(sweep, radius, head=0.4, **style):
    """An arc of ``sweep`` radians at ``radius``, a chevron at its tip."""
    if abs(sweep) < 1e-6:
        return Line(points=np.zeros((1, 3)), fit=False, **style)

    # The arc r (cos φ, sin φ), φ from 0 to θ, sampled in proportion to the turn
    n = max(3, int(abs(sweep) / (2 * np.pi) * 40))
    phi = np.linspace(0.0, sweep, n)
    arc = np.column_stack([radius * np.cos(phi), radius * np.sin(phi), 0.0 * phi])

    # The chevron: tip ± (d/2) r̂ − (d/2) ŵ, with ŵ the direction of travel
    d = head * radius
    radial = np.array([np.cos(sweep), np.sin(sweep), 0.0])
    travel = np.sign(sweep) * np.array([-np.sin(sweep), np.cos(sweep), 0.0])
    tip = radius * radial
    barbs = [tip + d / 2 * (-radial - travel), tip, tip + d / 2 * (radial - travel)]
    points = np.vstack([arc, barbs])

    return Line(points=points, fit=False, **style)


###############################################################################
# The pendulum
###############################################################################


def pendulum_look(plant):
    """The mount behind the pivot, and the link: a rod, a bob and a hub."""
    length = plant.params["l"]

    plate = Circle(radius=0.07 * length, color="#9ca3af", fill=True)
    link = [
        rod(length, 0.02 * length, color="#374151"),
        Circle(radius=0.10 * length, center=(0.0, -length, 0.0), color="#2563eb", fill=True),
        Circle(radius=0.035 * length, color="#111827", fill=True),
    ]

    return {"world": [plate], "link": link}


def pendulum_glyphs(plant, x, u):
    """The torque: a third of a turn at the input's limit, starting along the link."""
    length = plant.params["l"]
    sweep = u[0] * (2.0 * np.pi / 3.0) / plant.inputs["u"].upper[0]

    arc = torque_arc(sweep, length / 5.0, color="#dc2626", width=2.5)
    arc.pose = SE2(0.0, 0.0, -np.pi / 2.0)

    return {"link": [arc]}


###############################################################################
# The cart-pole
###############################################################################


def cartpole_look(plant):
    """The ground, the cart on its two wheels, and the pole with its two hubs."""
    L = plant.pole_length
    a = plant.cart_length
    b = plant.cart_height
    r = plant.wheel_radius

    cart = [
        Box(size=(a, b, plant.cart_depth), color="black", alpha=0.85),
        Circle(radius=r, center=(-a / 4, -b / 2, 0.0), color="black", fill=True),
        Circle(radius=r, center=(a / 4, -b / 2, 0.0), color="black", fill=True),
    ]
    pole = [
        Circle(radius=r, color="blue", fill=True),
        rod(L, 0.03 * L, color="blue"),
        Circle(radius=r, center=(0.0, -L, 0.0), color="blue", fill=True),
    ]

    return {"world": [ground_line(2.0 * plant.ground_half_width)], "body": cart, "pole": pole}


def cartpole_glyphs(plant, x, u):
    """The force: an arrow along ±x, 0.3 m per newton, its head on the cart."""
    F = u[0]
    length = 0.3 * abs(F)
    direction = np.array([np.sign(F) if F != 0.0 else 1.0, 0.0])

    force = arrow(-length * direction, direction, scale=length, head=0.15, color="red")

    return {"force": [force]}
