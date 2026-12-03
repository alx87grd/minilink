"""The live signal plot of a game: one redraw on matplotlib against one update on Plotly.

Round 1 (graphics decision 3) keeps Plotly for the games' live plot, on a reason it could not
measure: "a browser plot avoids a third windowing loop". The reason the history gives is a
measured one (8585604bc, 2026-11-24, the maintainer's ruling): the matplotlib live plot redraws
its whole figure, about 60 ms for five panels, every third frame of a 33 ms loop, so the session
falls behind real time; Plotly's page draws itself, under a millisecond a frame on the
session's side.

The script opens today's ``LiveSignalPlotOutput`` on the racecar of the racecar game,
with the game's own signals (``plot=("slip", "grip")``) and with the default ones (``x`` and
``u``, one panel per component), headless at this machine's default resolution, and times, median of
N redraws after warm-up:

- matplotlib: ``publish`` (every frame redraws) plus the canvas draw a window would do (Agg);
- Plotly: ``publish`` (the data handed to the figure; the browser draws it).

Run with PYTHONPATH=$PWD.
"""

import statistics
import time

import numpy as np

N = 30
WARM = 5


def racecar():
    from minilink import UdeSRacecarDyn

    return UdeSRacecarDyn(wheel_angles=True)


def time_publish(renderer, signals):
    from minilink.simulation.realtime.live_plot import LiveSignalPlotOutput

    car = racecar()
    out = LiveSignalPlotOutput(signals=signals, renderer=renderer, show=False, every=1)
    out.open(car)
    n_panels = len(out.fig.axes) if renderer == "matplotlib" else None
    x, u = np.asarray(car.x0, float), np.zeros(car.m)
    times = []
    for k in range(1, WARM + N + 1):
        x = x + 0.01
        t0 = time.perf_counter()
        out.publish(0.033 * k, x, u)
        if renderer == "matplotlib":
            out.fig.canvas.draw()  # what the window does with the redrawn figure
        times.append(time.perf_counter() - t0)
    out.close()
    return statistics.median(times[WARM:]), n_panels, out.resolved_signals


def main():
    for signals, renderer in (
        (("slip", "grip"), "matplotlib"),
        (("slip", "grip"), "plotly"),
        (None, "matplotlib"),
        (None, "plotly"),
    ):
        t, panels, signals = time_publish(renderer, signals)
        print(f"{renderer}: {1000 * t:.2f} ms a redraw (median of {N}); panels {panels}; "
              f"signals {signals}")


if __name__ == "__main__":
    main()
