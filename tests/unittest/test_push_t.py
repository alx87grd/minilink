"""Push-T: the quasi-static contact of the disc and the block."""

import numpy as np

from minilink.catalog import PushT


def test_the_block_does_not_move_without_contact():
    plant = PushT()

    dx = plant.f(plant.x0, np.array([0.1, 0.0]))

    assert np.allclose(dx, [0.1, 0.0, 0.0, 0.0, 0.0])


def test_a_push_through_the_centroid_translates_the_block():
    plant = PushT()
    radius = plant.params["radius"]
    y_top = plant.boxes(plant.params)[0][1][1]
    x = np.array([0.0, y_top + radius - 1e-9, 0.0, 0.0, 0.0])

    dx = plant.f(x, np.array([0.0, -0.1]))

    assert np.allclose(dx, [0.0, -0.1, 0.0, -0.1, 0.0], atol=1e-6)


def test_the_push_stays_in_the_friction_cone_and_turns_with_the_scene():
    plant = PushT()
    rng = np.random.default_rng(0)
    mu = plant.params["mu"]
    contacts = 0
    for _ in range(500):
        p = rng.uniform([-0.09, -0.12], [0.09, 0.07])
        r, n, distance = plant.nearest_point(p, plant.params)
        if not 0.013 < distance < 0.015:
            continue
        u = rng.uniform(-0.1, 0.1, 2)
        dx = plant.f(np.array([*p, 0.0, 0.0, 0.0]), u)
        lam = dx[2:4]
        lam_n = n @ lam
        lam_t = n[0] * lam[1] - n[1] * lam[0]
        contacts += lam_n > 0.0
        assert lam_n >= -1e-12
        assert abs(lam_t) <= mu * lam_n + 1e-9

        # The whole scene turned by a quarter turn
        R = np.array([[0.0, -1.0], [1.0, 0.0]])
        dx_turned = plant.f(np.array([*(R @ p), 0.0, 0.0, np.pi / 2]), R @ u)
        assert np.allclose(dx_turned[2:4], R @ lam, atol=1e-9)
        assert np.isclose(dx_turned[4], dx[4], atol=1e-9)
    assert contacts > 5
