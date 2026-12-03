"""Does jaxnet's mini rig analysis need minimal=False? (round-1 decision 4 drops the keyword)

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD:/home/user/jaxnet \
        python cleanroom/round2/control/test_minimal_jaxnet.py

Runs the code cells of jaxnet's demos/minirig_analysis.ipynb (read only) with a 0.5 s trim, as
jaxnet's own test does, the figures off, then reads the cod-end channel P_cod (276 states) with
cancellation on (today's default, the only mode round 1 keeps) and off (minimal=False, what the
notebook passes), and prints the pole and zero counts, the right-half-plane zero the notebook's
text names, and the time of each call.
"""

import json
import sys
import time
import warnings
from pathlib import Path

import numpy as np

from minilink.analysis import pzmap
from minilink.core.diagram import DiagramSystem

NOTEBOOK = Path("/home/user/jaxnet/demos/minirig_analysis.ipynb")

compute_trajectory = DiagramSystem.compute_trajectory
DiagramSystem.compute_trajectory = lambda self, tf=None, *a, **k: compute_trajectory(self, 0.5, *a, **k)
DiagramSystem.animate = lambda self, *a, **k: None
for name in ("plot_bode", "plot_pzmap", "plot_root_locus", "plot_step_response", "plot_trajectory"):
    for cls in DiagramSystem.__mro__:
        if name in vars(cls):
            setattr(DiagramSystem, name, lambda self, *a, **k: None)
            break

namespace = {"__name__": "__main__"}
for cell in json.loads(NOTEBOOK.read_text())["cells"]:
    if cell["cell_type"] == "code":
        src = "".join(cell["source"])
        src = "\n".join(l for l in src.splitlines() if ".plot_" not in l)
        exec(src, namespace)

P_cod = namespace["P_cod"]
print("states:", P_cod.n)
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "control"))
from prototype.analysis import pzmap as prototype_pzmap  # noqa: E402

t0 = time.perf_counter()
z, p, k = prototype_pzmap(P_cod)
print(f"round-1 prototype (pairs cancelled by distance): {len(p)} poles, {len(z)} zeros, "
      f"poles within 3 rad/s {np.sum(np.abs(p) < 3.0)}, {time.perf_counter() - t0:.2f} s")

for minimal in (False, True):
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        t0 = time.perf_counter()
        try:
            z, p, k = pzmap(P_cod, minimal=minimal)
        except np.linalg.LinAlgError as error:
            print(f"minimal={minimal}: LinAlgError: {error}")
            continue
        dt = time.perf_counter() - t0
    rhp = z[(z.real > 0) & (np.abs(z) < 3.0)]
    slow = p[np.abs(p) < 3.0]
    print(
        f"minimal={minimal}: {len(p)} poles ({len(slow)} within 3 rad/s), {len(z)} zeros, "
        f"RHP zeros within 3 rad/s {np.round(rhp, 3)}, gain {k:.4g}, {dt:.2f} s, "
        f"warnings: {[str(w.message)[:160] for w in caught]}"
    )
