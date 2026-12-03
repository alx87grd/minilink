"""The drone example's analysis section (rewritten by the maintainer after round 1) on today and on the prototype.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round2/control/test_drone_analysis.py

examples/drone_learns_to_fly_with_PPO.py (commit fb463e126, 2026-12-03, after round 1 ran) now
reads, on the trained neural loop at hover: the network's gain through a diagram wire,
jacobian(closed_loop, of="controller:u", wrt="x", x_bar=hover); the poles verb,
poles(closed_loop, x_bar=hover); a Bode from a disturbance port added by closed_loop; and the
region of attraction. Round 1 drops the poles verb (decision 13) and the diagram wires (its
linearization middle point). The training is cut to 4 096 steps: the law is whatever it is, both
sides read the same network.
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
source = (ROOT / "examples" / "drone_learns_to_fly_with_PPO.py").read_text()
head = source.split("########################################################\n### Simulation")[0]
head = head.replace("TRAINING_TIMESTEPS = 600_000", "TRAINING_TIMESTEPS = 4_096")
head = head.replace("planner.plot_learning_curve()\nplanner.plot_control_law()\n", "")
namespace = {"__name__": "drone"}
exec(head, namespace)

from minilink import control, jacobian, poles  # noqa: E402
from minilink.analysis import bode, region_of_attraction  # noqa: E402

sys.path.insert(0, str(ROOT / "cleanroom" / "control"))
import prototype  # noqa: E402

controller = namespace["planner"].controller
plant = namespace["plant"]
closed_loop = controller @ plant
hover = np.zeros(6)

K_today = jacobian(closed_loop, of="controller:u", wrt="x", x_bar=hover)
print("today: jacobian through the wire controller:u, shape", np.shape(K_today))
try:
    K_proto = prototype.jacobian(closed_loop, "controller:u", "x", hover)
    print("prototype: same wire, max |difference|", float(np.max(np.abs(K_proto - K_today))))
except Exception as error:
    print(f"prototype: jacobian through a wire: {type(error).__name__}: {error}")

p_today = np.sort_complex(poles(closed_loop, x_bar=hover))
print("today: poles(closed_loop, x_bar=hover):", np.round(p_today, 4).tolist())
print("prototype: has a poles verb?", hasattr(prototype, "poles"))
try:
    lin = prototype.linearize(closed_loop, hover)
    A_proto = lin.A()
except Exception as error:
    print(f"prototype: linearize(closed_loop, hover): {type(error).__name__}: {error}")
    A_proto = prototype.jacobian(closed_loop, "f", "x", hover)
p_proto = np.sort_complex(np.linalg.eigvals(A_proto))
print("prototype: eig of A, max |difference| to today's poles", float(np.max(np.abs(p_proto - p_today))))

disturbed = control.closed_loop(controller, plant, reference=False, disturbance=True)
w = np.logspace(-1, 2, 50)
_, mag_today, _ = bode(disturbed, x_bar=hover, of=("y", 1), wrt=("d", 0), w=w)
try:
    _, mag_proto, _ = prototype.bode(disturbed, hover, of=("y", 1), wrt=("d", 0), w=w)
    print("prototype: Bode from d to z, max |dB difference|", float(np.max(np.abs(mag_proto - mag_today))))
except Exception as error:
    print(f"prototype: Bode from the disturbance port: {type(error).__name__}: {error}")

try:
    region = region_of_attraction(closed_loop, hover)
    print("today: region of attraction level", region.level)
except Exception as error:
    print(f"today: region of attraction: {type(error).__name__}: {error}")
try:
    region_p = prototype.region_of_attraction(closed_loop, hover)
    print("prototype: region of attraction level", getattr(region_p, "level", region_p))
except Exception as error:
    print(f"prototype: region of attraction: {type(error).__name__}: {error}")
