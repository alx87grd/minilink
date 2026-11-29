"""Parameter trees: the nested ``params`` dicts of composed objects, read and written by path."""

from __future__ import annotations

import hashlib
import inspect
import sys
from dataclasses import dataclass

import numpy as np

###############################################################################
# Public API
###############################################################################


class ParamTree(dict):
    """
    A tree of numbers, nested dicts whose leaves are numbers: a part held at two paths is one dict.

    A car that is the plant and the system of a limit is one dict at ``"plant"``
    and at ``"U.field"``, as the live objects hold it, so an edit at either path
    is one write. JAX reads the tree as it is: each number once, whatever the
    paths that reach it, so a gradient, a batch axis or a ``tree_map`` acts on the
    number once and every path reads the result.

    What keeps a shared part one dict, in every tree:

    - a part is shared as a dict, by identity; an array two dicts hold is two numbers;
    - every tree minilink hands out is a ``ParamTree`` (a tool's, a problem's, a
      diagram's, a sum's and a composite value's), and a tree is rebuilt through this
      module's functions, never by a hand-written walk;
    - assigning a tree to an object writes its numbers into the dicts already held;
    - a tree a tool or a verb takes is refused when a shared part arrives as two dicts
      (:func:`require_complete`; a compiled evaluator checks the pairs of paths
      :func:`held_twice` names).

    JAX names each number by its first path and keeps the keys in their order, so
    two trees of one structure have one key order (a tool's entry puts a tree in
    its own, :func:`canonical_tree`). JAX knows the type once it is loaded and a
    tree is built or copied: a tree built before JAX was imported is JAX's pytree
    once copied (``copy.deepcopy(tool.params)``).
    """

    # Whether JAX knows the type: set by register_param_tree
    registered = False

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        register_with_loaded_jax()

    def __reduce_ex__(self, protocol):
        # A tree built before JAX loaded, copied after: the copy is JAX's pytree
        register_with_loaded_jax()

        return super().__reduce_ex__(protocol)


@dataclass(frozen=True)
class Batched:
    """A parameter tree whose drawn leaves carry a leading trial axis, and its axes tree (``0`` drawn, ``None`` shared)."""

    tree: dict
    axes: dict


def own_params(
    doc="The object's numbers: this instance's own (``{}`` until it sets some).",
):
    """
    The ``params`` of a base class: each instance's own dict, ``{}`` until it assigns one.

    Read, it is the instance's own tree, or a new empty dict for an instance
    that holds none (nothing is written on read, and no dict is shared between
    instances). Assigned a dict, it declares the instance's numbers anew in the
    dict it already holds, its nested dicts too: each keeps its identity, so a
    composite holding it (``{"plant": plant.params}``) and a part another object
    also holds stay current; a part the dict holds at two keys is given as one
    dict, else refused; ``None`` empties it. The first assignment, or anything
    but a dict, is stored as given.
    """

    def get(self):
        return self.__dict__.get("params", {})

    def set_(self, value):
        own = self.__dict__.get("params")
        if isinstance(own, dict) and value is None:
            value = {}
        if isinstance(own, dict) and isinstance(value, dict) and own is not value:
            # The new numbers in the held dicts: every holder sees them
            pairs = held_twice(own)
            require_held_once(
                value,
                [pair for pair in pairs if all(holds_path(value, at) for at in pair)],
            )
            write_in_place(own, value)
            return
        self.__dict__["params"] = value

    return OwnParams(get, set_, doc=doc)


def param_view(key):
    """An attribute that reads and writes ``self.params[key]``: a view of the one home of the number."""

    def read(self):
        return self.params[key]

    def write(self, value):
        self.params[key] = value

    return property(read, write, doc=f"View of ``params[{key!r}]``.")


class OwnParams(property):
    """The ``params`` property of a base class (:func:`own_params`): an assignment declares the object's tree anew, written in place."""


def held_params(
    doc="The numbers of the parts, each at its key, and the object's own beside them.",
):
    """
    The ``params`` of a composite value: the tree it holds, each part's own dict at its key.

    The tree is built once, by the constructor's assignment, a
    :class:`ParamTree` holding each part's ``params`` by reference beside the
    composite's own numbers, so a number has one home and an edit anywhere
    lands in it. Assigned again, the
    tree is complete, checked whole before the first write, and routed: a
    part's entry goes to that part, written in place, and an own number is
    written in place. The class names its parts with ``param_parts()``, a
    nested mapping of the tree's shape whose leaves are the part objects.
    """

    def get(self):
        return self.__dict__["params"]

    def set_(self, value):
        tree = self.__dict__.get("params")
        if tree is None:
            self.__dict__["params"] = ParamTree(value)
            return
        route_tree(tree, value, self.param_parts())

    return HeldParams(get, set_, doc=doc)


class HeldParams(property):
    """The ``params`` property of a composite value (:func:`held_params`): an assignment routes to the parts."""


def delegated_params(attribute, doc="The numbers of the object it wraps."):
    """
    The ``params`` of a wrapper: the tree of the object at ``attribute``, read and assigned through it.

    An input box is its box's numbers, a uniform law its box's, a margin field
    its set's: one home, the wrapped object's.
    """

    def get(self):
        return getattr(self, attribute).params

    def set_(self, value):
        getattr(self, attribute).params = value

    return DelegatedParams(get, set_, doc=doc, attribute=attribute)


class DelegatedParams(property):
    """The ``params`` property of a wrapper (:func:`delegated_params`): its wrapped object's."""

    def __init__(self, fget, fset, doc, attribute):
        super().__init__(fget, fset, doc=doc)
        self.attribute = attribute


def member_keys(members) -> list:
    """
    The keys of a composite's members in its tree: each member's class name, a repeat numbered from 2 (``"BallSet"``, ``"BallSet_2"``).

    A member keyed by what it is, not by its position, keeps its key when the
    members are reordered, so a recorded tree still names it.
    """
    keys = []
    seen = {}
    for member in members:
        name = type(member).__name__
        seen[name] = seen.get(name, 0) + 1
        keys.append(name if seen[name] == 1 else f"{name}_{seen[name]}")

    return keys


def split_path(path):
    """A dotted path (``"controller.Kp"``; a nested box ``"plant/motor.R"``) as its keys."""
    return path.replace("/", ".").split(".")


def lookup(tree, path):
    """The leaf of ``tree`` at ``path`` (a dotted string or a sequence of keys); refuse a path that names none."""
    node = tree
    for depth, part in enumerate(split_path(path) if isinstance(path, str) else path):
        require_entry(node, part, path, depth)
        node = node[part]

    return node


def with_leaf(tree, path, value):
    """
    A copy of ``tree`` with the leaf at ``path`` replaced, at every path that reaches it.

    ``path`` is a dotted string or a sequence of keys. The dict that holds the
    leaf is copied with the new value, and every dict that holds it, at any
    path, is copied in turn: a part held at two paths stays one dict. The
    rest of the tree is shared with ``tree``, not copied.
    """
    holder, last = holder_of(tree, path)

    return rebuilt(tree, {id(holder): {**holder, last: value}})


def require_named_once(tree, paths):
    """Refuse a path of ``paths`` that names no number (a misspelled key, a whole part), and two that reach one number: a number held at two paths is named once."""
    seen = {}
    for path in paths:
        name = path if isinstance(path, str) else ".".join(path)
        holder, last = holder_of(tree, path)
        if isinstance(holder[last], dict):
            raise ValueError(
                f"{name!r} names a part of the parameters ({list(holder[last])}), "
                "not a number: name each of its numbers"
            )
        number = (id(holder), last)
        if number in seen:
            raise ValueError(
                f"{name!r} and {seen[number]!r} are one number: the part that holds "
                "it is held at both paths. Name it once."
            )
        seen[number] = name


def number_of(tree, path):
    """The number at ``path`` by identity, its holding dict and key: the same at every path that reaches it."""
    holder, last = holder_of(tree, path)

    return (id(holder), last)


def held_twice(tree) -> list:
    """The pairs ``(first path, other path)`` at which ``tree`` holds one dict, each a tuple of keys, in the order the walk meets them."""
    seen = {}
    pairs = []

    def walk(node, path):
        if not isinstance(node, dict) or not node:
            return
        if id(node) in seen:
            pairs.append((seen[id(node)], path))
            return
        seen[id(node)] = path
        for key, value in node.items():
            walk(value, (*path, key))

    walk(tree, ())

    return pairs


def require_held_once(tree, pairs):
    """Refuse ``tree`` when a pair of :func:`held_twice` holds two dicts: a part given as two copies."""
    for first, other in pairs:
        require_one_dict(lookup(tree, other), lookup(tree, first), other, first)


def path_in(tree, part, path):
    """
    The path under ``tree[part]`` of the number at ``path``, a tuple of keys; ``None`` when the part does not hold it.

    A number held at two paths is the part's when the dict that holds it is
    one of the part's, at any depth: ``("k",)`` for ``"U.field.k"`` when the
    limit's field holds the plant's dict.
    """
    holder, last = holder_of(tree, path)

    return path_to(tree[part], holder, last) if part in tree else None


def first_path(tree, path):
    """The first path, in the tree's order, that reaches the number at ``path``: the one name of a number held at two paths (``("plant", "k")`` for ``"U.field.k"``)."""
    holder, last = holder_of(tree, path)

    return path_to(tree, holder, last)


def holds_path(tree, path):
    """Whether ``tree`` has an entry at every key of ``path`` (a dotted string or a sequence of keys)."""
    node = tree
    for key in split_path(path) if isinstance(path, str) else path:
        if not isinstance(node, dict) or key not in node:
            return False
        node = node[key]

    return True


def set_leaf(tree, path, value):
    """Insert ``value`` at the keys ``path`` of ``tree`` in place, creating nested dicts."""
    for key in path[:-1]:
        tree = tree.setdefault(key, {})
    tree[path[-1]] = value


def merge_tree(tree, override):
    """``tree`` with the entries of ``override`` replacing its own, recursively; a part held at two paths stays one dict (:func:`merged_once`)."""
    if isinstance(override, Batched):
        override = override.tree

    return merged_once(tree, override, checked_keys=False)


def map_leaves(fn, tree, *others):
    """
    ``tree`` with ``fn(leaf, *other_leaves)`` at each leaf: a part held at two paths stays one dict, its leaves mapped once.

    ``others`` are trees of ``tree``'s shape (an axes tree), read at the same
    paths.
    """
    if not isinstance(tree, dict):
        return fn(tree, *others)
    memo = {}

    def walk(node, rest):
        require_no_cycle(memo, node)
        if id(node) in memo:
            return memo[id(node)]
        memo[id(node)] = None
        mapped = ParamTree()
        for key, value in node.items():
            at_key = [other[key] for other in rest]
            if isinstance(value, dict):
                mapped[key] = walk(value, at_key)
            else:
                mapped[key] = fn(value, *at_key)
        memo[id(node)] = mapped
        return mapped

    return walk(tree, others)


def merge_known(tree, override):
    """
    ``tree`` with the leaves of ``override`` replacing its own: the one merge at a boundary.

    A partial tree is checked against the structure it merges onto: a key the
    tree lacks raises and names the known ones, a subtree given as a leaf (or a
    leaf as a subtree) raises, and a leaf of a new shape raises (a ``None``
    leaf, such as a seed at its mean, takes any value). A list or tuple leaf
    becomes an array: a tree's containers are dicts. A part ``tree`` holds at
    two paths is one dict in the result too, and given as one (:func:`merged_once`).
    """
    return merged_once(tree, override, checked_keys=True)


def checked(tree, reference):
    """
    The tree a verb runs on: ``reference`` for ``None``, else ``tree`` checked complete against it.

    Complete trees everywhere (DESIGN §4, "Parameters"): a tree given to a verb
    names every entry of the tool's own tree, in the same shapes
    (:func:`require_complete`), so nothing is merged and nothing is left to a
    default. A list or tuple leaf becomes an array: a tree's containers are dicts.
    """
    if tree is None:
        return reference
    require_complete(tree, reference)

    # Checked whole: the merge only rebuilds it in the reference's dicts
    return merged_once(reference, tree, checked_keys=False)


def require_complete(tree, reference, path=(), checked_parts=None):
    """
    Refuse a tree that does not name every entry of ``reference``, or names one it lacks.

    The check of a tree a composite routes to one of its parts: at every level
    the same keys, a leaf where a leaf is, a subtree where a subtree is, and
    each leaf in its reference's shape. A ``None`` leaf on either side (a seed
    at its mean) and a distribution standing where a number goes are not
    shape-checked. A part ``reference`` holds at two paths is given as one
    dict, and checked once: given as two dicts, it is refused.
    """
    if isinstance(reference, dict):
        if not isinstance(tree, dict):
            raise ValueError(
                f"{where_of(path)} is a subtree: give a dict of its entries, got "
                f"{type(tree).__name__}"
            )
        checked_parts = {} if checked_parts is None else checked_parts
        if reference and id(reference) in checked_parts:
            first, first_at = checked_parts[id(reference)]
            require_one_dict(tree, first, path, first_at)
            return
        checked_parts[id(reference)] = (tree, path)
        unknown = [key for key in tree if key not in reference]
        missing = [key for key in reference if key not in tree]
        if unknown or missing:
            raise ValueError(
                f"{where_of(path)} is a complete tree: "
                + "; ".join(
                    f"{label} {keys}"
                    for label, keys in (("unknown", unknown), ("missing", missing))
                    if keys
                )
                + f"; the known entries are {list(reference)} (a tree at other numbers "
                "is the tool's own, edited: p = tool.params, a copy on a tool)"
            )
        for key, value in tree.items():
            require_complete(value, reference[key], (*path, key), checked_parts)
        return
    if isinstance(tree, dict):
        raise ValueError(f"{where_of(path)} is a leaf, got a dict")
    if tree is None or reference is None or is_law(tree) or is_law(reference):
        return
    if np.shape(tree) != np.shape(reference):
        raise ValueError(
            f"{where_of(path)} has shape {np.shape(reference)}, got {np.shape(tree)}"
        )


def flatten(tree, prefix=()):
    """Yield ``(keys, leaf)`` pairs of a nested parameter dict, depth-first; ``None`` has none."""
    if tree is None:
        return
    if not isinstance(tree, dict):
        raise TypeError(
            f"params must be a dict (nested for diagrams), got {type(tree).__name__}"
        )
    for key, value in tree.items():
        if isinstance(value, dict):
            yield from flatten(value, prefix + (key,))
        else:
            yield prefix + (key,), value


def flat_leaves(tree):
    """The leaves of a nested dict, in order (a tree that is not a dict is its one leaf)."""
    if isinstance(tree, Batched):
        tree = tree.tree
    if isinstance(tree, dict):
        return [leaf for value in tree.values() for leaf in flat_leaves(value)]

    return [tree]


def float_leaves(tree):
    """``tree`` with every leaf a float NumPy array (``None``, an empty entry, kept); a part held at two paths is one dict in the copy too."""
    return map_leaves(
        lambda leaf: None if leaf is None else np.asarray(leaf, dtype=float), tree
    )


def canonical_tree(tree, reference, memo=None):
    """
    ``tree`` with each leaf in the dtype and shape of the leaf at its path in ``reference``: one trace for every value.

    A Python ``9.0``, ``np.float64(9.0)``, a ``9`` or a 0-d array given for a
    leaf compiled as a ``(1,)`` float array all become that array, so a jitted
    function of the tree traces once. A leaf with no reference (or a ``None``
    reference) becomes a NumPy array of its own type; a leaf whose size differs
    from its reference (a batch axis in front) keeps its shape. A part both
    trees hold at two paths is converted once: one dict in the result too.
    """
    if not isinstance(tree, dict):
        return canonical_leaf(tree, reference)
    memo = {} if memo is None else memo
    pair = (id(tree), id(reference))
    if pair not in memo:
        own = reference if isinstance(reference, dict) else {}

        # In the reference's key order: a tree whose keys come reordered is one trace
        keys = [key for key in own if key in tree]
        keys += [key for key in tree if key not in own]
        converted = ParamTree()
        for key in keys:
            value = tree[key]
            if isinstance(value, dict):
                converted[key] = canonical_tree(value, own.get(key), memo)
            else:
                converted[key] = canonical_leaf(value, own.get(key))
        memo[pair] = converted

    return memo[pair]


def tree_digest(tree) -> bytes:
    """A digest of a tree's structure and values: every numeric leaf by its dtype, shape and bytes (a JAX array's too), a tracer by its identity."""
    digest = hashlib.blake2b(digest_size=16)

    # A leaf held at two paths is read once
    read = {}
    for path, leaf in flatten_any(tree):
        if id(leaf) not in read:
            read[id(leaf)] = leaf_bytes(leaf)
        digest.update(repr(path).encode())
        digest.update(read[id(leaf)])

    return digest.digest()


###############################################################################
# Internal machinery
###############################################################################


def holds_own_tree(obj) -> bool:
    """
    Whether assigning ``obj.params`` declares its tree whole, written in place: a leaf's own dict, not a composite's routing.

    A system's plain attribute or the base classes' :func:`own_params` holds
    the tree; a composite's own ``params`` property routes each entry of a
    complete tree to its parts; a wrapper is what it wraps.
    """
    descriptor = inspect.getattr_static(type(obj), "params", None)
    if isinstance(descriptor, DelegatedParams):
        return holds_own_tree(getattr(obj, descriptor.attribute))

    return descriptor is None or isinstance(descriptor, OwnParams)


def route_tree(tree, value, parts, path=()):
    """
    Route ``value`` into the held ``tree``: each part's entry to the part, each own number in place.

    The tree given is complete (:func:`require_complete`, checked before the
    first write): a part that holds its own tree takes its entry whole, a
    composite part routes its entry itself, an own number is written in place.
    """
    if not path:
        value = assigned_tree(value, tree)
    for key, entry in value.items():
        part = parts.get(key)
        if isinstance(part, dict):
            route_tree(tree[key], entry, part, (*path, key))
        elif part is not None and holds_own_tree(part):
            # An empty entry moves nothing: a part with no numbers (a user's frozen
            # field) is never written
            if entry:
                part.params = entry
        elif part is not None:
            part.params = entry
        else:
            tree[key] = entry


def write_in_place(own, value):
    """
    Declare ``value``'s numbers anew inside the dict ``own``, each nested dict ``own`` holds written in place: no dict a holder holds is swapped.

    Every entry is read before the first write (:func:`detached`): a dict of
    ``own`` given at another key (its subtrees swapped) gives the numbers it held.
    """

    def write(node, entry):
        for key in [key for key in node if key not in entry]:
            del node[key]
        for key, item in entry.items():
            inner = node.get(key)
            if isinstance(inner, dict) and isinstance(item, dict) and inner is not item:
                write(inner, item)
            else:
                node[key] = item

    write(own, detached(value, own))


def assigned_tree(value, tree):
    """The tree an assignment to a composite writes: ``value`` checked complete against the composite's ``tree`` (:func:`require_complete`) before any write, and :func:`detached` from it."""
    require_complete(value, tree)

    return detached(value, tree)


def detached(value, tree):
    """``value`` with every dict ``tree`` holds copied as it is now: a write into ``tree`` never reads its own result (two of its dicts given swapped)."""
    held = set()

    def collect(node):
        if isinstance(node, dict) and id(node) not in held:
            held.add(id(node))
            for entry in node.values():
                collect(entry)

    collect(tree)

    return read_before_write(value, held, {})


def read_before_write(value, held, memo):
    """``value`` with each dict of ``held`` (ids of the dicts a write changes) copied as it is now, recursively, so a write in place never reads its own result; a part held twice stays one copy."""
    if not isinstance(value, dict):
        return value
    if id(value) not in memo:
        copied = {
            key: read_before_write(entry, held, memo) for key, entry in value.items()
        }
        same = id(value) not in held and all(copied[key] is value[key] for key in value)
        memo[id(value)] = value if same else copied

    return memo[id(value)]


def register_with_loaded_jax():
    """
    Register :class:`ParamTree` with JAX once JAX is loaded: the one entry to the registration.

    Called when minilink loads JAX, at this module's import, and when a tree
    is built or copied, so a tree built before the user imported JAX is JAX's
    pytree once copied (``copy.deepcopy(tool.params)``).
    """
    jax = sys.modules.get("jax")
    if ParamTree.registered or jax is None:
        return

    register_param_tree(jax)


def register_param_tree(jax):
    """
    Register :class:`ParamTree` as a JAX pytree: its distinct numbers are its leaves, each named by its path, its shared dicts its structure.

    A dict held at two paths is walked once, at its first path: its numbers
    are leaves there, and the other path is a link the rebuilt tree restores.
    Each nested dict is a :class:`ParamBranch`, so JAX names a leaf by its keys,
    ``['U']['field']['k']``.
    """
    DictKey = jax.tree_util.DictKey

    def flatten_tree(tree):
        seen = {}
        links = []

        def branch(node, path):
            seen[id(node)] = path
            kept = {}
            for key, value in node.items():
                if isinstance(value, dict) and id(value) in seen:
                    links.append(((*path, key), seen[id(value)]))
                    continue
                if isinstance(value, dict):
                    value = branch(value, (*path, key))
                kept[key] = value
            return ParamBranch(tuple(node), kept)

        root = branch(tree, ())

        return root.kept, (root.keys, tuple(root.kept), tuple(links))

    def unflatten_tree(structure, children):
        keys, kept, links = structure
        tree = ParamBranch.unflatten((keys, kept), children)
        for path, first in links:
            set_leaf(tree, path, lookup(tree, first))

        return tree

    def keyed(kept):
        return [(DictKey(key), value) for key, value in kept.items()]

    def flatten_root(tree):
        kept, structure = flatten_tree(tree)
        return tuple(kept.values()), structure

    def flatten_root_with_keys(tree):
        kept, structure = flatten_tree(tree)
        return keyed(kept), structure

    def flatten_branch(node):
        return tuple(node.kept.values()), (node.keys, tuple(node.kept))

    def flatten_branch_with_keys(node):
        return keyed(node.kept), (node.keys, tuple(node.kept))

    # Registered once, through register_with_loaded_jax; a module reloaded finds the
    # types JAX already knows
    ParamTree.registered = True
    register = jax.tree_util.register_pytree_with_keys
    try:
        register(ParamTree, flatten_root_with_keys, unflatten_tree, flatten_root)
        register(
            ParamBranch,
            flatten_branch_with_keys,
            ParamBranch.unflatten,
            flatten_branch,
        )
    except ValueError:
        return


class ParamBranch:
    """A nested dict of a :class:`ParamTree` as JAX walks it: its keys in order, and the entries walked there (a dict met again is a link of the root)."""

    def __init__(self, keys, kept):
        self.keys = keys
        self.kept = kept

    @staticmethod
    def unflatten(structure, children):
        """The dict rebuilt as a :class:`ParamTree`, in its keys' order; a link's key holds ``None`` until the root restores it."""
        keys, kept = structure
        entries = dict(zip(kept, children))

        return ParamTree({key: entries.get(key) for key in keys})


def rebuilt(tree, replaced):
    """
    ``tree`` with each dict whose ``id`` is in ``replaced`` swapped for its new dict, wherever it is held.

    Each dict is rebuilt once, so a part held at two paths stays one dict; a
    dict above a replaced one is copied, every other one is shared with
    ``tree``. A new dict's own subtrees are rebuilt the same way. The result is
    a :class:`ParamTree`.
    """
    memo = {}

    def walk(node):
        if not isinstance(node, dict):
            return node
        require_no_cycle(memo, node)
        if id(node) not in memo:
            memo[id(node)] = None
            base = replaced.get(id(node), node)
            children = {key: walk(value) for key, value in base.items()}
            same = base is node and all(children[key] is node[key] for key in node)
            memo[id(node)] = node if same else ParamTree(children)
        return memo[id(node)]

    root = walk(tree)

    return root if isinstance(root, ParamTree) else ParamTree(root)


def path_to(node, holder, last):
    """The first path under ``node``, depth first, to the entry ``last`` of the dict ``holder``; ``None`` when ``node`` does not hold it."""
    seen = set()

    def walk(node, keys):
        if node is holder:
            return (*keys, last)
        if not isinstance(node, dict) or id(node) in seen:
            return None
        seen.add(id(node))
        for key, value in node.items():
            found = walk(value, (*keys, key))
            if found is not None:
                return found
        return None

    return walk(node, ())


def holder_of(tree, path):
    """``(holder, key)``: the dict of ``tree`` that holds the entry at ``path``, and the entry's key."""
    *keys, last = split_path(path) if isinstance(path, str) else path
    holder = tree
    for depth, key in enumerate(keys):
        require_entry(holder, key, path, depth)
        holder = holder[key]
    require_entry(holder, last, path, len(keys))

    return holder, last


def require_entry(node, key, path, depth):
    """Refuse a path whose key at ``depth`` is not an entry of ``node``, naming the path and the entries there."""
    if isinstance(node, dict) and key in node:
        return
    keys = split_path(path) if isinstance(path, str) else list(path)
    at = ".".join(map(str, keys[:depth])) or "the root"
    known = list(node) if isinstance(node, dict) else "a number, no entries"

    raise KeyError(
        f"{'.'.join(map(str, keys))!r} names no number of the parameters: "
        f"{at} has {known}"
    )


def merged_once(tree, override, checked_keys):
    """
    ``tree`` with ``override``'s entries merged in, each dict of ``tree`` merged once wherever it is held.

    A part ``tree`` holds at two paths is one dict, and ``override`` gives it as
    that one dict (its own copy, ``copy.deepcopy(tool.params)``, keeps it so): a
    part given as two dicts is refused, under a JAX trace too. ``checked_keys``
    refuses a key ``tree`` lacks and checks each leaf's shape; without it, a new
    key is added.
    """
    merged = {}
    given = {}

    def merge(node, value, path):
        if node and id(node) in given:
            first, first_at = given[id(node)]
            require_one_dict(value, first, path, first_at)
            return
        given[id(node)] = (value, path)
        own = merged[id(node)] = dict(node)
        for key, entry in value.items():
            if checked_keys:
                require_known_key(key, node)
            if isinstance(node.get(key), dict) and isinstance(entry, dict):
                merge(node[key], entry, (*path, key))
                continue
            if checked_keys:
                if isinstance(node[key], dict):
                    require_subtree(key, entry)
                if not (is_law(entry) or is_law(node[key])):
                    require_same_shape(key, entry, node[key])

            # A list or tuple leaf becomes an array: a tree's containers are dicts
            own[key] = np.asarray(entry) if isinstance(entry, (list, tuple)) else entry

    merge(tree, override, ())

    return rebuilt(tree, merged)


def where_of(path):
    """A path as a refusal names it: ``params['plant']['k']``."""
    return "params" + "".join(f"[{key!r}]" for key in path)


def require_no_cycle(memo, node):
    """Refuse a parameter tree that holds itself: ``node`` met again inside its own walk (its ``memo`` entry still open)."""
    if memo.get(id(node), False) is not None:
        return

    raise ValueError(
        "a parameter tree holds itself (a dict inside its own entries): a tree of "
        "numbers is nested dicts without cycles"
    )


def require_one_dict(given, first, path, first_at):
    """Refuse a part given as two dicts: ``given`` at ``path`` is not ``first``, the dict at ``first_at``."""
    if given is first:
        return

    at = ".".join(map(str, path))
    first_name = ".".join(map(str, first_at))
    item = "p" + "".join(f"[{key!r}]" for key in first_at)

    raise ValueError(
        f"{at!r} and {first_name!r} hold one part, given here as two dicts: a dict set "
        f"at one path (write into the part instead, {item}[key] = value), a plain "
        "dict through a JAX transform (transform the tool's own tree, a ParamTree), "
        "or a tree read back from a file (write its numbers into a copy of the "
        "tool's own tree, p = copy.deepcopy(tool.params))"
    )


def canonical_leaf(leaf, reference):
    """One leaf in its reference's dtype and, when the sizes agree, its shape."""
    numeric = isinstance(
        leaf, (int, float, complex, list, tuple, np.ndarray, np.generic)
    )
    if leaf is None or isinstance(leaf, bool) or not (numeric or is_jax_value(leaf)):
        return leaf
    if reference is None or isinstance(reference, bool):
        return leaf if is_jax_value(leaf) else np.asarray(leaf)
    reference = (
        np.asarray(reference) if isinstance(reference, (list, tuple)) else reference
    )
    dtype = np.result_type(reference)
    shape = np.shape(reference)

    # A JAX value already in the reference's dtype and shape, strongly typed, passes
    # as it is: a tree held on the device is never copied (a weak scalar converts)
    if is_jax_value(leaf) and not getattr(leaf, "weak_type", True):
        if leaf.dtype == dtype and tuple(leaf.shape) == shape:
            return leaf

    # A value its reference's dtype cannot hold (2.5 for an integer default) promotes
    # instead: one more trace, never a truncated number
    own = leaf.dtype if hasattr(leaf, "dtype") else np.asarray(leaf).dtype
    if not np.can_cast(own, dtype, "same_kind"):
        dtype = np.result_type(own, dtype)

    # A JAX value (a tracer under an outer transform) keeps its module
    value = (
        strong_jax(leaf, dtype) if is_jax_value(leaf) else np.asarray(leaf, dtype=dtype)
    )
    if value.shape != shape and value.size == int(np.prod(shape)):
        value = value.reshape(shape)

    return value


def strong_jax(value, dtype):
    """A JAX value in ``dtype`` with a strong type (a weak scalar would trace apart)."""
    # A real cycle: backends imports this module
    from minilink.core.backends import require_jax

    return require_jax().lax.convert_element_type(value, dtype)


def is_tracer(value) -> bool:
    """Whether ``value`` is a JAX tracer: a value inside a trace, not an array."""
    if not is_jax_value(value):
        return False
    # A real cycle: backends imports this module
    from minilink.core.backends import require_jax

    return isinstance(value, require_jax().core.Tracer)


def is_jax_value(value) -> bool:
    """Whether ``value`` is a JAX array or tracer (told by its type's module)."""
    return type(value).__module__.startswith("jax")


def flatten_any(tree, prefix=()):
    """Yield ``(keys, leaf)`` pairs of any nested dict, a non-dict tree its one leaf."""
    if isinstance(tree, dict):
        for key, value in tree.items():
            yield from flatten_any(value, prefix + (key,))
        return
    yield prefix, tree


def leaf_bytes(leaf) -> bytes:
    """What a digest reads of one leaf: its type, shape and bytes (a JAX array's too); a traced value its identity."""
    if is_tracer(leaf):
        return b"tracer" + id(leaf).to_bytes(8, "little")
    if is_jax_value(leaf):
        leaf = np.asarray(leaf)
    if leaf is None or isinstance(leaf, (bool, str)):
        return repr(leaf).encode()
    if isinstance(leaf, (list, tuple)) and np.asarray(leaf).dtype.kind in "biufc":
        leaf = np.asarray(leaf)
    if isinstance(leaf, (int, float, complex, np.ndarray, np.generic)):
        array = np.asarray(leaf)
        return f"{array.dtype}{array.shape}".encode() + array.tobytes()

    return b"obj" + id(leaf).to_bytes(8, "little")


def is_law(value) -> bool:
    """Whether ``value`` is a distribution standing where a number goes (it draws: ``sample``)."""
    return hasattr(value, "sample") and not isinstance(value, (np.ndarray, np.generic))


def require_known_key(key, tree):
    """Refuse a key the tree does not have, naming the ones it has."""
    if key not in tree:
        raise ValueError(
            f"params has no entry {key!r}; the known entries are {sorted(tree)}"
        )


def require_subtree(key, value):
    """Refuse a leaf where the tree has a subtree."""
    if not isinstance(value, dict):
        raise ValueError(
            f"params[{key!r}] is a subtree: give a dict of its entries, got "
            f"{type(value).__name__}"
        )


def require_same_shape(key, value, node):
    """Refuse a subtree where the tree has a leaf, or a leaf of another shape."""
    if isinstance(value, dict):
        raise ValueError(f"params[{key!r}] is a leaf, got a dict")
    if value is None or node is None:
        return
    shape, expected = np.shape(value), np.shape(node)
    if shape != expected:
        raise ValueError(
            f"params[{key!r}] has shape {expected}, got {shape}: a value may change, "
            "its shape is the program's structure"
        )


# JAX already loaded (imported before minilink): ParamTree is its pytree from the start
register_with_loaded_jax()
