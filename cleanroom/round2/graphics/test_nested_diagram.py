"""A nested diagram's picture: today's rerouted wires against round 1's boundary nodes.

Round 1 (graphics decision 9, middle) keeps the HTML port tables and drops the wire
rerouting into nested diagrams: a wire into a nested diagram stops at a boundary node inside
its box instead of going on to the inner block's port. The rerouting is the maintainer's own
change of 2026-10-02 (bf46a5656), and the research user jaxnet draws nested diagrams: the
trawl game (the rig, a diagram of 20-odd blocks, inside the game's diagram) and its loops
around the rig in the analysis notebooks.

For the trawl game of ``jaxnet/demos/trawl_game.py`` (built, not run) and the racecar MPC
loop round 1 compared, the script counts the Graphviz nodes and edges each side draws and
writes both sources to ``out_diagram/``. Run with PYTHONPATH=$PWD:/home/user/jaxnet.
"""

import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "cleanroom/graphics/prototype"))
OUT = HERE / "out_diagram"


def trawl_game():
    from jaxnet import flying_trawl_system

    from minilink.blocks.routing import Gain
    from minilink.core.diagram import DiagramSystem

    rig = flying_trawl_system(solver="dynamic", speed=0.0)
    game = DiagramSystem()
    game.name = "Trawl game"
    game.add_subsystem(rig, "rig")
    game.add_subsystem(Gain(1000.0, dim=1), "kN")
    game.add_input_port("thrust", dim=1, nominal_value=np.array([20.0]))
    game.add_input_port("altitude_target", dim=1, nominal_value=np.array([5.0]))
    game.connect("input", "thrust", "kN", "u")
    game.connect("kN", "y", "rig", "thrust")
    game.connect("input", "altitude_target", "rig", "altitude_target")
    return game


def counts(source):
    """Nodes and edges of a Graphviz source (node statements and ``->`` lines)."""
    edges = len(re.findall(r"->", source))
    nodes = len(re.findall(r"^\s*\"?[\w:./-]+\"?\s*\[", source, flags=re.M))
    return nodes, edges


def main():
    import verbs

    OUT.mkdir(exist_ok=True)
    for name, build in (("trawl_game", trawl_game),):
        sys_ = build()
        today = sys_.plot_diagram(show=False).figure.source
        proto_record = verbs.plot_diagram(sys_, show=False)
        proto = proto_record.figure.source
        (OUT / f"{name}_today.dot").write_text(today)
        (OUT / f"{name}_prototype.dot").write_text(proto)
        print(f"{name}: today {counts(today)} (nodes, edges); prototype {counts(proto)}; "
              f"clusters today {today.count('subgraph cluster')}, prototype "
              f"{proto.count('subgraph cluster')}")


if __name__ == "__main__":
    main()
