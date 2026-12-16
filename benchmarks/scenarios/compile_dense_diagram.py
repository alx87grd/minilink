"""Compile: a dense diagram of integrators and summing junctions, compiled and called on NumPy and JAX."""

import numpy as np

from benchmarks.harness import measure, report
from minilink import DiagramSystem
from minilink.blocks import Integrator, Source, Sum

SIZES = {"tiny": 50, "full": 200}  # integrators
F_CALLS = {"numpy": 1_000, "jax": 10_000}  # each a few tenths of a second at tiny


def scenario(size="full"):
    n_nodes = SIZES[size]

    # Node i integrates the sum of up to five earlier nodes, drawn once with a fixed seed
    rng = np.random.default_rng(0)
    diagram = DiagramSystem()
    diagram.add_subsystem(Source(value=[1.0]), "source")
    diagram.add_subsystem(Integrator(), "node0")
    diagram.connect("source", "y", "node0", "u")
    for i in range(1, n_nodes):
        inputs = rng.choice(i, size=min(i, 5), replace=False)
        diagram.add_subsystem(Integrator(), f"node{i}")
        diagram.add_subsystem(Sum(signs=np.ones(inputs.size)), f"sum{i}")
        for port, j in enumerate(inputs):
            diagram.connect(f"node{j}", "y", f"sum{i}", f"in{port}")
        diagram.connect(f"sum{i}", "y", f"node{i}", "u")

    x = np.linspace(-1.0, 1.0, diagram.n)
    u = np.zeros(diagram.m)
    dx_native = np.asarray(diagram.f(x, u))

    for backend, n_calls in F_CALLS.items():
        # compile() and its first call of f, against the diagram's own f
        evaluator = measure(
            lambda backend=backend: diagram.compile(backend=backend),
            lambda evaluator, backend=backend: {
                f"dx_residual_{backend}": np.max(
                    np.abs(np.asarray(evaluator.f(x, u, 0.0)) - dx_native)
                )
            },
            name=f"compile_{backend}",
        )

        # Many calls of the compiled f
        def calls(evaluator=evaluator, n_calls=n_calls):
            for _ in range(n_calls):
                dx = evaluator.f(x, u, 0.0)
            return dx

        measure(
            calls,
            lambda dx, backend=backend: {f"dx_sum_{backend}": np.sum(np.asarray(dx))},
            name=f"f_{backend}",
            work=n_calls,
            unit="f calls",
        )


if __name__ == "__main__":
    report(scenario)
