"""A part two holders hold (DESIGN §4, "Parameters", rule 2): read at its first path, its other paths following it."""

import copy

import numpy as np
import pytest

from minilink.core.params import require_first, shared_paths, tied

# The pieces: the table of a tree's shared parts, and the tie


def test_the_table_maps_each_other_path_to_its_first_and_the_tie_copies_it():
    inner = {"s": np.array([1.0])}
    plant = {"k": np.array([1.0]), "terrain": inner}
    track = {"width": np.array([2.0]), "terrain": inner}
    view = {
        "controller": {"path": track, "empty": {}},
        "U": {"field": plant},
        "cost": {"T": {"path": track}, "empty": {}},
        "plant": plant,
        "x0": np.zeros(2),
    }

    # The walk: plant, cost, the sets, then the other entries; an empty dict is no part
    shared = shared_paths(view)
    assert shared == {
        ("cost", "T", "path", "terrain"): ("plant", "terrain"),
        ("U", "field"): ("plant",),
        ("controller", "path"): ("cost", "T", "path"),
    }
    assert list(shared) == [("cost", "T", "path", "terrain"), *list(shared)[1:]]
    assert list(view) == ["controller", "U", "cost", "plant", "x0"]

    # A share inside a share: met once, under its first holder
    nested = {"cost": {"a": inner}, "X": {"b": track}, "U": {"b": track}}
    assert shared_paths(nested) == {
        ("X", "b", "terrain"): ("cost", "a"),
        ("U", "b"): ("X", "b"),
    }

    # The tie: each other path holds its first path's subtree, in the table's order
    tree = copy.deepcopy(nested)
    tree["X"]["b"] = {"width": np.array([5.0]), "terrain": {"s": np.array([9.0])}}
    tree["U"]["b"] = {"width": np.array([7.0]), "terrain": {"s": np.array([8.0])}}
    out = tied(tree, shared_paths(nested))
    assert (
        out["U"]["b"] is out["X"]["b"] and out["X"]["b"]["terrain"] is out["cost"]["a"]
    )
    np.testing.assert_array_equal(out["U"]["b"]["terrain"]["s"], [1.0])
    np.testing.assert_array_equal(out["U"]["b"]["width"], [5.0])
    np.testing.assert_array_equal(tree["X"]["b"]["terrain"]["s"], [9.0])  # a copy

    # A path through an other path is refused, naming the first
    require_first("plant.k", shared)
    with pytest.raises(ValueError, match="'U.field.k' is 'plant.k'"):
        require_first("U.field.k", shared)


@pytest.mark.optional
@pytest.mark.jax
def test_the_tie_runs_under_jit():
    jax = pytest.importorskip("jax")
    plant = {"k": np.array([1.0])}
    shared = shared_paths({"plant": plant, "U": {"field": plant}})

    @jax.jit
    def read(tree):
        tree = tied(tree, shared)
        return tree["U"]["field"]["k"] * 10.0 + tree["plant"]["k"]

    tree = {"plant": {"k": np.array([2.0])}, "U": {"field": {"k": np.array([5.0])}}}
    np.testing.assert_array_equal(read(tree), [22.0])
