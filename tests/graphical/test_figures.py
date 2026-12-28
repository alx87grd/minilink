"""Figures and what ``show`` does."""

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
import pytest

from minilink import DynamicSystem
from minilink.graphical import (
    Arrows,
    Contour,
    FigureSpec,
    Heatmap,
    Note,
    Panel,
    RefLine,
    Surface,
    Trace,
    draw,
)
from minilink.graphical.common import environment
from minilink.graphical.common.environment import override_env, resolve_show
from minilink.graphical.phase_plane.phase_plane import phase_plane_figure

matplotlib.use("Agg")


RENDERERS = ("matplotlib", "plotly")

X = np.linspace(-1.0, 1.0, 11)
Y = np.linspace(-2.0, 2.0, 21)
Z = np.add.outer(Y**2, X**2)  # z[j, i] at (x[i], y[j])
GX, GY = np.meshgrid(X, Y)


def one_panel(*layers, **panel):
    return FigureSpec(panels=(Panel(layers=layers, **panel),))


LAYERS = {
    "markers": one_panel(Trace(X, X, mode="markers", marker="o-open")),
    "fill": one_panel(Trace([0, 1, 1, 0], [0, 0, 1, 1], fill=True, color="red")),
    "reference and note": one_panel(RefLine("y", 0.5), Note("hello")),
    "contour": one_panel(Contour(X, Y, Z, levels=(1.0, 2.0), color="black")),
    "contour band": one_panel(
        Contour(X, Y, Z, levels=(0.5, 1.5), filled=True, color="#cfe3f7")
    ),
    "quiver": one_panel(Arrows(GX, GY, -GY, GX)),
    "stream": one_panel(Arrows(GX, GY, -GY, GX, style="stream")),
    "trace": one_panel(Trace(X, X**2, label="x²")),
    "heatmap": one_panel(Heatmap(X, Y, Z, colorbar="z")),
    "surface": one_panel(Surface(X, Y, Z), is_3d=True),
}


@pytest.mark.parametrize("renderer", RENDERERS)
@pytest.mark.parametrize("layer", LAYERS)
def test_every_layer_draws_on_every_renderer(layer, renderer):
    pytest.importorskip(renderer)
    assert draw(LAYERS[layer], renderer=renderer, show=False).figure is not None
    plt.close("all")


@pytest.mark.parametrize("renderer", RENDERERS)
def test_a_tick_offset_labels_the_colour_bar_by_the_shifted_values(renderer):
    pytest.importorskip(renderer)
    spec = one_panel(Heatmap(X, Y, Z, vmin=0.0, vmax=4.0, tick_offset=10.0))
    result = draw(spec, renderer=renderer, show=False)
    if renderer == "plotly":
        labels = list(result.figure.data[0].colorbar.ticktext)
    else:
        labels = [t.get_text() for t in result.figure.axes[1].get_yticklabels()]
    assert labels[0] == "10.0"
    plt.close("all")


def test_a_figure_without_a_panel_is_refused_by_name():
    with pytest.raises(ValueError, match="at least one panel"):
        draw(FigureSpec(panels=()), show=False)


@pytest.mark.parametrize(
    "host, plot, message",
    [
        (LAYERS["trace"], FigureSpec(panels=(Panel(), Panel())), "panel"),
        (LAYERS["trace"], LAYERS["surface"], "3-D plot draws on 3-D axes"),
        (LAYERS["surface"], LAYERS["trace"], "2-D plot does not draw on 3-D axes"),
        (LAYERS["heatmap"], LAYERS["heatmap"], "colour bar"),
    ],
)
def test_axes_refuse_a_plot_they_cannot_take_by_name(host, plot, message):
    drawn = draw(host, show=False)
    with pytest.raises(ValueError, match=message):
        draw(plot, ax=drawn.axes)
    plt.close("all")


def test_plotly_takes_no_axes():
    pytest.importorskip("plotly")
    fig, ax = plt.subplots()
    with pytest.raises(ValueError, match="takes no ax="):
        draw(LAYERS["trace"], renderer="plotly", ax=ax, show=False)
    plt.close(fig)


def test_axes_that_share_an_axis_widen_together():
    """A plot's limits are not dropped on an empty panel whose shared axis already shows another plot."""
    fig, (left, right) = plt.subplots(1, 2, sharey=True)
    draw(one_panel(Trace(X, X), y_lim=(-1.0, 1.0)), ax=left)
    draw(one_panel(Trace(X, 5 * X), y_lim=(-5.0, 5.0)), ax=right)
    assert right.get_ylim() == (-5.0, 5.0) and left.get_ylim() == (-5.0, 5.0)
    plt.close(fig)


def test_a_record_in_a_list_of_axes_is_refused_by_name():
    first = draw(LAYERS["trace"], show=False)
    with pytest.raises(ValueError, match="pass ax=result.axes"):
        draw(LAYERS["trace"], ax=[first])
    plt.close("all")


@pytest.fixture
def place(monkeypatch):
    """Set the session (environment, matplotlib backend, display), then resolve."""

    def resolve(show, renderer, *, env, backend="agg", display=True, headless=False):
        override_env(env)
        monkeypatch.setattr(
            environment, "mpl_backend_is_inline", lambda: backend == "inline"
        )
        monkeypatch.setattr(
            environment,
            "mpl_backend_is_non_interactive",
            lambda: backend in ("inline", "agg"),
        )
        monkeypatch.setattr(environment, "has_display", lambda: display)
        monkeypatch.delenv("SDL_VIDEODRIVER", raising=False)
        if headless:
            monkeypatch.setenv("MINILINK_HEADLESS", "1")
        else:
            monkeypatch.delenv("MINILINK_HEADLESS", raising=False)
        return resolve_show(show, renderer)

    yield resolve
    override_env(None)


# show=True in Jupyter: inline, matplotlib only with the inline backend, pygame in its window
@pytest.mark.parametrize(
    "renderer, backend, expected",
    [
        ("matplotlib", "inline", "inline"),
        ("matplotlib", "widget", "window"),
        ("matplotlib", "agg", None),
        ("plotly", "agg", "inline"),
        ("meshcat", "agg", "inline"),
        ("graphviz", "agg", "inline"),
        ("pygame", "agg", "window"),
    ],
)
def test_a_notebook_shows_inline(place, renderer, backend, expected):
    assert place(True, renderer, env="jupyter", backend=backend) == expected


@pytest.mark.parametrize("renderer", ["matplotlib", "plotly", "meshcat", "graphviz"])
def test_colab_shows_inline(place, renderer):
    assert place(True, renderer, env="colab", backend="inline") == "inline"


def test_a_phase_plane_holds_the_other_states_at_the_reference():
    class Coupled(DynamicSystem):  # ẋ₁ = x₃
        def __init__(self):
            super().__init__(3, input_dim=1)

        def f(self, x, u, t=0.0, params=None):
            return np.array([x[2], x[0], 0.0])

    figure = phase_plane_figure(
        Coupled(), x_ref=[0.0, 0.0, 7.0], bounds=((-1, 1), (-1, 1)), grid_shape=(3, 3)
    )
    arrows = figure.panels[0].layers[0]
    _, _, V, W = list(vars(arrows).values())[:4]
    np.testing.assert_allclose(V, 7.0)
    np.testing.assert_allclose(W, [[-1.0, 0.0, 1.0]] * 3)
