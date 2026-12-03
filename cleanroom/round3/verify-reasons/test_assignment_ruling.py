"""The 2026-12-01 ruling (fb00f1a6c): what a whole-tree assignment does to a part two objects hold.

Round 2 (core-1, item 4a) calls the parameter descriptors accretion if the ruling is reversed
to "an assignment rebinds". The ruling's own reason: rebinding "would leave every holder of the
replaced dict stale". This script runs the case on today's library and on a plain attribute
(the round-2 proposal), and the jaxnet NetStep case round 2 cites.

Run from the worktree root: PYTHONPATH=$PWD python cleanroom/round3/verify-reasons/test_assignment_ruling.py
"""

import sys

import numpy as np

sys.path.insert(0, "tests/unittest")
from test_shared_parameters import SpringCart, SpringLaw  # noqa: E402


def xdd(loop):
    return float(loop.f(np.array([1.0, 0.0]), np.zeros(0), 0.0)[1])


def main():
    # Today: a whole-tree assignment at the plant writes into the dict both blocks hold
    spring = {"k": 1.0}
    cart, law = SpringCart(spring), SpringLaw(spring)
    loop = law @ cart
    cart.params = {"spring": {"k": 2.0}}
    print(f"today, cart.params = {{'spring': {{'k': 2}}}}: law k = {law.params['spring']['k']}, "
          f"cart k = {cart.params['spring']['k']}, loop xdd = {xdd(loop):+.3f} (both at 2: -4)")

    # The proposal: a plain attribute that rebinds (no descriptor), the same two-holder case
    class PlainCart:
        def __init__(self, spring):
            self.params = {"spring": spring}

    class PlainLaw:
        def __init__(self, spring):
            self.params = {"spring": spring}

    spring = {"k": 1.0}
    cart, law = PlainCart(spring), PlainLaw(spring)
    cart.params = {"spring": {"k": 2.0}}
    print(f"plain attribute, the same assignment: law k = {law.params['spring']['k']}, "
          f"cart k = {cart.params['spring']['k']} (the law holds the replaced dict: stale)")

    # The item write, the same under both
    spring = {"k": 1.0}
    cart, law = SpringCart(spring), SpringLaw(spring)
    loop = law @ cart
    cart.params["spring"]["k"] = 2.0
    print(f"item write cart.params['spring']['k'] = 2: law k = {law.params['spring']['k']}, "
          f"loop xdd = {xdd(loop):+.3f}")

    # jaxnet's NetStep: self.params = net.params at construction
    try:
        sys.path.insert(0, "/home/user/jaxnet")
        import inspect

        from jaxnet.net_step import NetStep  # noqa: F401

        src = inspect.getsource(NetStep.__init__)
        print("NetStep.__init__ assigns self.params = net.params:", "self.params = net.params" in src)
    except Exception as exc:  # jaxnet's import needs its own setup
        print("jaxnet NetStep import failed:", type(exc).__name__, exc)


if __name__ == "__main__":
    main()
