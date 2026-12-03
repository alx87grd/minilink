"""``sys.render(x, u, t)`` against a one-sample ``animate``: does a one-frame animate cover it?

Round 1 (graphics decision 11) drops ``render`` because "a one-frame ``animate`` covers it".
Its users found in round 2: jaxnet's ``demos/femnet_static.py`` and ``getting_started.ipynb``
draw a net at its equilibrium (a state, no run) with
``net.render(x, u, 0.0, is_3d=True, renderer="meshcat", camera=view(...))``, and jaxnet's
headless harness mirrors ``render``; pyro's ``show(q)`` / ``show3(q)`` were the same verb.

Three checks, headless:

1. pendulum, matplotlib: ``render`` and ``animate`` of a one-sample ``Trajectory`` draw the same
   pixels (the figure drawn on Agg, compared as arrays);
2. jaxnet's trawl rig, Meshcat, with a 4x4 camera: the two pages hold the same commands
   (objects and poses, the page's packed commands compared as data);
3. round 1's prototype ``animate`` on the one-sample run: does it draw, on matplotlib and on
   Meshcat, and does it take the camera?

Run from the worktree root with PYTHONPATH=$PWD:/home/user/jaxnet.
"""

import base64
import re
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "cleanroom/graphics/prototype"))


def one_sample(x, u, t=0.0):
    from minilink.core.trajectory import Trajectory

    return Trajectory(t=np.array([t]), x=np.asarray(x, float)[:, None], u=np.asarray(u, float)[:, None])


def pixels(figure):
    figure.canvas.draw()
    return np.asarray(figure.canvas.buffer_rgba()).copy()


def page_commands(result):
    import umsgpack

    with tempfile.TemporaryDirectory() as folder:
        html = result.save(Path(folder, "page.html")).read_text()
    packed = re.findall(r"data:application/octet-binary;base64,([A-Za-z0-9+/=]+)", html)
    return [umsgpack.unpackb(base64.b64decode(c)) for c in packed]


def comparable(commands):
    """The commands as sortable data: type, path, and the matrix or object kind."""
    out = []
    for c in commands:
        if c["type"] == "set_transform":
            out.append(("T", c["path"], tuple(np.round(c["matrix"], 9))))
        elif c["type"] == "set_object":
            obj = c["object"]
            kind = obj.get("object", {}).get("type") if isinstance(obj, dict) else None
            out.append(("O", c["path"], kind))
        else:
            out.append((c["type"], c.get("path"), None))
    return sorted(out, key=repr)


def main():
    from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

    # 1. matplotlib, the pendulum
    pendulum = Pendulum()
    x, u = np.array([1.0, 0.0]), np.zeros(pendulum.m)
    a_result = pendulum.render(x, u, 0.0, show=False)
    a = pixels(a_result.figure)
    b_result = pendulum.animate(one_sample(x, u), show=False)
    b = pixels(b_result.figure)
    a_title = a_result.figure.axes[0].get_title()
    b_title = b_result.figure.axes[0].get_title()
    same = a.shape == b.shape and np.array_equal(a, b)
    mask = (a != b).any(axis=2)
    rows = np.flatnonzero(mask.any(axis=1))
    box = (int(rows.min()), int(rows.max())) if len(rows) else None
    print(f"1. pendulum, matplotlib: render {a.shape} vs one-sample animate {b.shape}; "
          f"identical pixels: {same}; pixels that differ: {int(mask.sum())}, rows {box} "
          f"of {a.shape[0]}; titles: {a_title!r} / {b_title!r}")

    # 2. Meshcat, jaxnet's trawl rig with a 4x4 camera
    from jaxnet import flying_trawl_system, view

    rig = flying_trawl_system(solver="dynamic", speed=0.0)
    x = np.asarray(rig.x0, float)
    u = np.concatenate([np.atleast_1d(rig.inputs[p].nominal_value) for p in rig.inputs])
    camera = view(np.zeros(3), toward=(-1.0, -0.9, 0.7), distance=85.0)
    rendered = rig.render(x, u, 0.0, is_3d=True, renderer="meshcat", camera=camera, show=False)
    animated = rig.animate(one_sample(x, u), is_3d=True, renderer="meshcat", camera=camera, show=False)
    ca, cb = comparable(page_commands(rendered)), comparable(page_commands(animated))
    print(f"2. trawl rig, Meshcat: render {len(ca)} commands, one-sample animate {len(cb)}; "
          f"same commands: {ca == cb}")
    if ca != cb:
        only_a = [c for c in ca if c not in cb][:3]
        only_b = [c for c in cb if c not in ca][:3]
        print("   only in render:", only_a)
        print("   only in animate:", only_b)

    # 3. round 1's prototype on the one-sample run
    import verbs

    for name, sys_, xx, uu, kw in (
        ("pendulum, matplotlib", pendulum, np.array([1.0, 0.0]), np.zeros(pendulum.m), {}),
        ("trawl rig, meshcat", rig, x, u, {"renderer": "meshcat", "is_3d": True, "camera": camera}),
    ):
        try:
            record = verbs.animate(sys_, one_sample(xx, uu), show=False, **kw)
            print(f"3. prototype, {name}: drew {type(record).__name__} "
                  f"({'the camera keyword is accepted and ignored' if 'camera' in kw else 'no camera'})")
        except Exception as error:  # report, do not hide
            print(f"3. prototype, {name}: {type(error).__name__}: {error}")


if __name__ == "__main__":
    main()
