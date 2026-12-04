"""The integrated JAX boundary's cost, and whether a host-side conversion removes it (a probe, not a fix).

    MINILINK_HEADLESS=1 PYTHONPATH=$PWD taskset -c 2,3 python cleanroom/round3/stress-speed/probe_boundary.py

The integrated ``Compiled.canonical`` turns ``x``, ``u`` and ``t`` into JAX arrays (``jnp.asarray``)
before the jitted call: three device puts a call, eager. The probe times one warm ``f`` of the
cart-pole LQR loop and of the pendulum (median of 7 repeats of 300 calls), as the prototype has it
and with ``canonical`` converting on the host instead (``np.asarray(·, float64)``, the same shapes
and dtype; a traced value is left to JAX), and counts the traces over seven calls with mixed
number types (an int, a list, a float32 array, a float64 array), the canonical boundary's purpose.
Today's library is timed in the same process order for reference (a separate process).
"""

import json
import statistics
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]


def per_call_us(fn, n=300, repeats=7):
    fn()
    times = []
    for _ in range(repeats):
        start = time.perf_counter()
        for _ in range(n):
            fn()
        times.append((time.perf_counter() - start) / n)
    return statistics.median(times) * 1e6


def systems():
    from minilink import CartPole, Pendulum, lqr

    plant = CartPole()
    x_up = np.array([0.0, np.pi, 0.0, 0.0])
    loop = lqr(plant, np.diag([1.0, 10.0, 1.0, 1.0]), np.array([[0.1]]), x_bar=x_up) @ plant
    return {"Pendulum": Pendulum(), "CartPole LQR loop": loop}


def host_canonical(self, x, u, t, params):
    """``canonical`` converting on the host: the jitted call takes NumPy arrays itself."""
    import jax
    from integrated.core.compile import require_x64, spread_checked

    require_x64()
    u = self.u_nominal if u is None else u
    traced = any(isinstance(v, jax.core.Tracer) for v in (x, u, t))
    xp = jax.numpy if traced else np
    x = xp.reshape(xp.asarray(x, dtype=np.float64), (self.n,))
    u = xp.reshape(xp.asarray(u, dtype=np.float64), (self.m,))
    t = xp.asarray(t, dtype=np.float64)
    P = self.snapshot if params is None else spread_checked(params, self.aliases)
    return x, u, t, P


def side(integrated, patched):
    out = {}
    for name, sys_ in systems().items():
        ev = sys_.compile(backend="jax")
        x, u = np.full(sys_.n, 0.1), np.zeros(sys_.m)
        us = per_call_us(lambda: ev.f(x, u, 0.0, None).block_until_ready())
        value = np.asarray(ev.f(x, u, 0.0, None)).tolist()
        traces = None
        if integrated:
            import jax

            count = [0]
            body = ev.f_body

            def counting(*args):
                count[0] += 1
                return body(*args)

            ev.jitted["f"] = jax.jit(counting)
            for xi in (list(x), x.astype(np.float32), x, np.zeros(sys_.n, int)):
                for ti in (0, 0.5):
                    ev.f(xi, u, ti, None)
            traces = count[0]
        out[name] = {"us_per_call": round(us, 1), "f": value, "traces_8_mixed_calls": traces}
    return out


def main():
    if "--side" in sys.argv:
        which = sys.argv[sys.argv.index("--side") + 1]
        sys.path.insert(0, str(ROOT))
        if which != "today":
            sys.path.insert(0, str(ROOT / "cleanroom" / "integrated"))
            import integrated.activate

            integrated.activate.install()
            if which == "host":
                from integrated.core.compile import Compiled

                Compiled.canonical = host_canonical
        import jax

        jax.config.update("jax_enable_x64", True)
        print(json.dumps(side(which != "today", which == "host")))
        return

    results = {}
    for which in ("today", "integrated", "host", "today", "integrated", "host"):
        out = subprocess.run([sys.executable, __file__, "--side", which], capture_output=True, text=True,
                             check=True)
        results.setdefault(which, []).append(json.loads(out.stdout.strip().splitlines()[-1]))
    for which, runs in results.items():
        for name in runs[0]:
            times = [r[name]["us_per_call"] for r in runs]
            print(f"{which:10s} {name:18s} f call {times} us  traces {runs[0][name]['traces_8_mixed_calls']}  "
                  f"f equal to today's: {runs[0][name]['f'] == results['today'][0][name]['f']}")
    (HERE / "probe_boundary.json").write_text(json.dumps(results, indent=1))


if __name__ == "__main__":
    main()
