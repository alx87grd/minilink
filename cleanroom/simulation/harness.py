"""Run one requirement script (or a notebook's code cells), its simulations captured; ``SIM_MODE=prototype`` puts the prototype in the area's place."""

import json
import os
import runpy
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

MODE = os.environ["SIM_MODE"]
CAPTURE = os.environ["SIM_CAPTURE"]
GAME_TF = float(os.environ.get("SIM_GAME_TF", "2.0"))

RUNS = []


def capture(traj):
    """Keep one run's arrays: t, x, u and every recorded signal."""
    if traj is None:
        return traj
    i = len(RUNS)
    arrays = {f"run{i:02d}/t": np.asarray(traj.t), f"run{i:02d}/x": np.asarray(traj.x),
              f"run{i:02d}/u": np.asarray(traj.u)}
    for name, value in (traj.signals or {}).items():
        arrays[f"run{i:02d}/signal/{name}"] = np.asarray(value)
    RUNS.append(arrays)
    return traj


def install():
    """Wrap the run verbs to capture their trajectories; in prototype mode, swap the area's engines."""
    import minilink.simulation as simulation
    import minilink.simulation.realtime as realtime
    import minilink.simulation.simulator as simulator_module
    from minilink.core.facades.simulation import DynamicSimulation

    original = DynamicSimulation.compute_trajectory

    def compute_trajectory(self, *args, **kwargs):
        return capture(original(self, *args, **kwargs))

    DynamicSimulation.compute_trajectory = compute_trajectory

    if MODE == "prototype":
        import prototype.realtime as proto_realtime
        from prototype.simulator import Simulator

        def simulator_shim(*args, solver_warnings=None, **kwargs):
            return Simulator(*args, **kwargs)

        simulator_module.Simulator = simulator_shim
        # The game facade passes the options the prototype drops (the facade's
        # consequence): sync, output and max_steps at their defaults, camera_axes
        class RealtimeShim(proto_realtime.RealtimeSimulator):
            def __init__(self, *args, sync="locked", output=None, max_steps=None, **kw):
                super().__init__(*args, **kw)

        class PygameShim(proto_realtime.PygameInput):
            def __init__(self, *args, camera_axes=None, **kw):
                super().__init__(*args, **kw)

        realtime_cls = RealtimeShim
        realtime.PygameInput = PygameShim
        realtime.RealtimeSimulator = realtime_cls
        simulation.RealtimeSimulator = realtime_cls
    else:
        realtime_cls = realtime.RealtimeSimulator

    # Every live session ends after GAME_TF simulated seconds; its run is captured
    init, run = realtime_cls.__init__, realtime_cls.run

    def bounded_init(self, *args, **kwargs):
        kwargs["tf"] = GAME_TF
        init(self, *args, **kwargs)

    def captured_run(self, *args, **kwargs):
        return capture(run(self, *args, **kwargs))

    realtime_cls.__init__ = bounded_init
    realtime_cls.run = captured_run


def script_of(path):
    """A script's path, or a notebook's code cells written out as one script."""
    if path.suffix != ".ipynb":
        return path
    cells = json.loads(path.read_text())["cells"]
    lines = []
    for cell in cells:
        if cell["cell_type"] != "code":
            continue
        for line in "".join(cell["source"]).splitlines():
            stripped = line.strip()
            if stripped.startswith(("%", "!")) or "get_ipython" in line:
                line = line[: len(line) - len(line.lstrip())] + "pass"
            lines.append(line)
        lines.append("")
    handle = tempfile.NamedTemporaryFile("w", suffix=".py", delete=False, dir=path.parent)
    handle.write("\n".join(lines))
    handle.close()
    return Path(handle.name)


def quiet_meshcat():
    """A browser is never opened nor waited for: Meshcat's open and wait do nothing."""
    try:
        import meshcat
    except ImportError:
        return
    meshcat.Visualizer.open = lambda self, *a, **k: None
    meshcat.Visualizer.wait = lambda self, *a, **k: None


def main(path):
    install()
    quiet_meshcat()
    sys.stdin = open(os.devnull)
    import matplotlib.pyplot as plt

    plt.show = lambda *a, **k: None
    script = script_of(path)
    start = time.perf_counter()
    try:
        sys.argv = [str(script)]
        runpy.run_path(str(script), run_name="__main__")
    finally:
        if script != path:
            script.unlink()
        merged = {k: v for arrays in RUNS for k, v in arrays.items()}
        np.savez(CAPTURE, **merged)
    print(f"{len(RUNS)} runs captured in {time.perf_counter() - start:.1f} s")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
