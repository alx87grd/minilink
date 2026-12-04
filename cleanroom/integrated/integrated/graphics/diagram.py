"""A block diagram as a Graphviz graph: one node per block, one edge per connection."""

from .figures import Figure

BOUNDARY = ("input", "output")


def diagram_graph(sys, *, expand=True):
    """The Graphviz graph of ``sys``: its blocks, its wires, a nested diagram as a cluster."""
    # Lazy import: the drawing library loads with the first diagram
    import graphviz

    graph = graphviz.Digraph(name=sys.name, graph_attr={"rankdir": "LR", "label": sys.name},
                             node_attr={"shape": "record", "fontsize": "11"})
    if hasattr(sys, "subsystems"):
        add_diagram(graph, sys, prefix="", expand=expand)
    else:
        # A leaf: its one block between its boundary ports
        graph.node("block", port_table(sys.name, sys), shape="plaintext")
        for port in sys.inputs:
            graph.node(boundary("", "input", port), port, shape="plaintext")
            graph.edge(boundary("", "input", port), f"block:i{fid(port)}")
        for port in sys.outputs:
            graph.node(boundary("", "output", port), port, shape="plaintext")
            graph.edge(f"block:o{fid(port)}", boundary("", "output", port))

    return graph


def add_diagram(graph, sys, *, prefix, expand):
    """The blocks and wires of one diagram level, named under ``prefix``."""
    # The boundary ports
    for port in sys.inputs:
        graph.node(boundary(prefix, "input", port), port, shape="plaintext")
    for port in sys.outputs:
        graph.node(boundary(prefix, "output", port), port, shape="plaintext")

    # The blocks, a nested diagram as a cluster of its own blocks
    for sys_id, block in sys.subsystems.items():
        if expand and hasattr(block, "subsystems"):
            with graph.subgraph(name=f"cluster_{prefix}{sys_id}") as cluster:
                cluster.attr(label=f"{sys_id}: {block.name}")
                add_diagram(cluster, block, prefix=f"{prefix}{sys_id}/", expand=expand)
        elif getattr(block, "diagram_shape", None) == "circle" or type(block).__name__ in SUMS:
            graph.node(f"{prefix}{sys_id}", "Σ", shape="circle")
        else:
            graph.node(f"{prefix}{sys_id}", port_table(sys_id, block), shape="plaintext")

    # The wires: {target: {port: (source, port)}}
    for target, ports in sys.connections.items():
        for target_port, wire in ports.items():
            if wire is None:
                # An input left open
                continue
            source, source_port = wire
            tail = endpoint(sys, prefix, source, source_port, "o", expand)
            head = endpoint(sys, prefix, target, target_port, "i", expand)
            graph.edge(tail, head, label=sign_of(sys, target, target_port))


def endpoint(sys, prefix, sys_id, port, side, expand):
    """A wire's end: a boundary node, a block's port field, or a nested diagram's own boundary."""
    if sys_id in BOUNDARY:
        return boundary(prefix, sys_id, port)
    block = sys.subsystems[sys_id]
    if expand and hasattr(block, "subsystems"):
        inner = "output" if side == "o" else "input"
        return boundary(f"{prefix}{sys_id}/", inner, port.split("[")[0])
    if getattr(block, "diagram_shape", None) == "circle" or type(block).__name__ in SUMS:
        return f"{prefix}{sys_id}"
    return f"{prefix}{sys_id}:{side}{fid(port)}"


def port_table(sys_id, block):
    """A block as a table: its inputs on the left, its name and id in the middle, its outputs on the right."""
    def column(ports, side):
        cells = "".join(f'<TR><TD PORT="{side}{fid(p)}">{p}</TD></TR>' for p in ports) or "<TR><TD> </TD></TR>"
        return f'<TABLE BORDER="0" CELLBORDER="1" CELLSPACING="0">{cells}</TABLE>'

    middle = f'<B>{block.name}</B><BR/><FONT COLOR="grey40">{sys_id}</FONT>'
    return (f'<<TABLE BORDER="1" CELLBORDER="0" CELLSPACING="0"><TR><TD>{column(block.inputs, "i")}</TD>'
            f'<TD BGCOLOR="grey92">{middle}</TD><TD>{column(block.outputs, "o")}</TD></TR></TABLE>>')


def sign_of(sys, target, port):
    """A summing junction's sign on the wire into input ``port``; no label elsewhere."""
    block = sys.subsystems.get(target)
    signs = getattr(block, "signs", None)
    if signs is None:
        return ""
    k = list(block.inputs).index(port)
    return "+" if signs[k] > 0 else "−"


def boundary(prefix, side, port):
    """The node of a diagram's own input or output port."""
    return f"{prefix}{side}.{fid(port)}"


def fid(port):
    """A port name as a Graphviz field id."""
    return "".join(c if c.isalnum() else "_" for c in port)


def plot_diagram(sys, *, expand=True, show=True):
    """The diagram drawn: a ``Figure`` holding the graph."""
    record = Figure(diagram_graph(sys, expand=expand), None, renderer="graphviz")
    if show:
        record.show()
    return record


# Today's blocks carry no drawing attribute
SUMS = ("Sum", "Error")
