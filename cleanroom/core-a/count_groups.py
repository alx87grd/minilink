"""Lines of the core area by group, today and in the prototype, as count_lines.py counts them.

python cleanroom/core-a/count_groups.py > cleanroom/core-a/count_groups.txt
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from count_lines import counts, files_of  # noqa: E402

GROUPS = {
    "A leaves, ports": ["minilink/core/system.py", "minilink/core/signals.py"],
    "B diagrams, wiring, operators, loop, roles, params": [
        "minilink/core/diagram.py",
        "minilink/core/wiring.py",
        "minilink/core/assembly.py",
        "minilink/core/operators.py",
        "minilink/core/closed_loop.py",
        "minilink/core/roles.py",
        "minilink/core/topology.py",
        "minilink/core/params.py",
    ],
    "C compile": ["minilink/core/compile"],
    "D clock (discrete/)": ["minilink/core/discrete"],
    "E facades, printing": [
        "minilink/core/facades",
        "minilink/core/exports.py",
        "minilink/core/options.py",
        "minilink/core/reporting.py",
        "minilink/core/inspect.py",
        "minilink/core/__init__.py",
    ],
    "F mechanical and linear pages": ["minilink/dynamics/abstraction"],
    "F blocks": ["minilink/blocks"],
    "G textbook objects": [
        "minilink/core/costs.py",
        "minilink/core/sets.py",
        "minilink/core/distributions.py",
        "minilink/core/fields.py",
        "minilink/core/shaping.py",
        "minilink/core/kinematics.py",
        "minilink/core/geometry",
        "minilink/core/trajectory.py",
        "minilink/core/backends.py",
    ],
    "prototype (all, harness included)": ["cleanroom/core-a/prototype"],
    "prototype harness (adopt.py)": ["cleanroom/core-a/prototype/adopt.py"],
}

if __name__ == "__main__":
    for name, paths in GROUPS.items():
        physical = code = 0
        for path in files_of(paths):
            p, c = counts(path)
            physical += p
            code += c
        print(f"{physical:6d} {code:6d}  {name}")
