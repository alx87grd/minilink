"""Do the 2-D track plot and the animation overlay compute the same corridor edges?

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round3/gaps-spatial/check_track_edges.py

``plotting.track_figure`` and ``overlays.track_boundaries`` each sample the centerline and
offset it by ``± w n``; the check compares the arrays they draw.
"""

import numpy as np

from minilink.core.geometry import circuit_waypoints, from_waypoints
from minilink.planning.spatial import ReferenceTrack
from minilink.planning.spatial.overlays import track_boundaries
from minilink.planning.spatial.plotting import track_figure

track = ReferenceTrack(from_waypoints(circuit_waypoints(length=6.0, width=4.0, radius=1.0)), half_width=0.6)
center, upper, lower = track_boundaries(track, n_samples=200)
spec = track_figure(track, bounds=None, n_samples=200, show_waypoints=False, title=None, figsize=(6, 6))
traces = spec.panels[0].layers
same = [
    np.array_equal(np.column_stack([traces[0].x, traces[0].y]), upper),
    np.array_equal(np.column_stack([traces[1].x, traces[1].y]), lower),
    np.array_equal(np.column_stack([traces[2].x, traces[2].y]), center),
]
print("upper, lower, centre identical:", same)
