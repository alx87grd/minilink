"""Compile: a compiled ``f`` against the equations written out by hand."""

import numpy as np

from minilink import DiagramSystem, Pendulum
from minilink.blocks import Integrator, Source, Sum


def test_a_dense_diagram_compiles_to_its_linear_equations(backend):
    # Node 0 integrates a unit source, node i the sum of up to five earlier nodes:
    # ẋ = N x + e₀, N_ij = 1 when node j feeds node i
    n_nodes = 40
    rng = np.random.default_rng(0)
    diagram = DiagramSystem()
    diagram.add_subsystem(Source(value=[1.0]), "source")
    diagram.add_subsystem(Integrator(), "node0")
    diagram.connect("source", "y", "node0", "u")
    N = np.zeros((n_nodes, n_nodes))
    for i in range(1, n_nodes):
        inputs = rng.choice(i, size=min(i, 5), replace=False)
        diagram.add_subsystem(Integrator(), f"node{i}")
        diagram.add_subsystem(Sum(signs=np.ones(inputs.size)), f"sum{i}")
        for port, j in enumerate(inputs):
            diagram.connect(f"node{j}", "y", f"sum{i}", f"in{port}")
            N[i, j] = 1.0
        diagram.connect(f"sum{i}", "y", f"node{i}", "u")

    # The state in the diagram's order, node by node
    order = [diagram.state_index[f"node{i}"][0] for i in range(n_nodes)]
    x_nodes = np.linspace(-1.0, 1.0, n_nodes)
    x = np.zeros(diagram.n)
    x[order] = x_nodes

    e0 = np.eye(n_nodes)[0]
    dx_nodes = N @ x_nodes + e0

    dx = np.asarray(diagram.compile(backend=backend).f(x, np.zeros(diagram.m), 0.0))
    np.testing.assert_allclose(dx[order], dx_nodes, rtol=0.0, atol=1e-14)


def test_the_compiled_pendulum_is_its_equation_of_motion(backend):
    # (m l² + I) θ̈ = τ − m g l sin θ − d θ̇
    pendulum = Pendulum()
    pendulum.params["d"] = 0.3
    m = pendulum.params["m"]
    l = pendulum.params["l"]
    I = pendulum.params["I"]
    g = pendulum.params["gravity"]
    d = pendulum.params["d"]
    evaluator = pendulum.compile(backend=backend)

    for theta, omega, tau in [(0.3, 0.2, 0.5), (2.0, -1.0, -1.5), (-3.0, 4.0, 0.0)]:
        theta_ddot = (tau - m * g * l * np.sin(theta) - d * omega) / (m * l**2 + I)
        dx = [omega, theta_ddot]

        dx_compiled = evaluator.f(np.array([theta, omega]), np.array([tau]), 0.0)
        np.testing.assert_allclose(np.asarray(dx_compiled), dx, rtol=1e-15, atol=1e-15)
