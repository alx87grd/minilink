"""The live cart-pole session against a fine RK4 reference: which side's physics is right.

Run from the worktree root after both sweeps (today's library, no activation):

    MINILINK_HEADLESS=1 PYTHONPATH=$PWD python cleanroom/round3/integrate-spine/measure_live.py

The game's plant as examples/game_mode/game_cartpole.py builds it, the nominal input (no
pilot), ``tf = 2 s``; the reference is RK4 at ``dt = 1e-5`` s on the frame grid.
"""

from pathlib import Path

import numpy as np

from minilink import CartPole

HERE = Path(__file__).resolve().parent

sys = CartPole()
sys.x0 = np.array([0.0, 0.2, 0.0, 0.0])
sys.params["m1"] = 2.0
sys.params["m2"] = 0.2
ref = sys.compute_trajectory(2.0, solver="rk4", dt=1e-5)

for side in ("today", "integrated"):
    run = np.load(HERE / "runs" / side / "examples_game_mode_game_cartpole.npz")
    t, x = run["traj.t"], run["traj.x"]
    x_ref = np.stack([np.interp(t, ref.t, row) for row in ref.x])
    print(f"{side:10s} frames {t.size}, largest |x - x_ref| over the frames {np.max(np.abs(x - x_ref)):.3g}")
