"""Push a T-shaped block to its goal pose with the arrow keys: real-time game mode."""

from minilink.catalog import PushT
from minilink.simulation import RealtimeSimulator
from minilink.simulation.realtime import PygameInput

########################################################
### The plant
########################################################

sys = PushT()

########################################################
### Real-time game
########################################################

rt_sim = RealtimeSimulator(
    sys,
    input=PygameInput(key_axes=[("right", "left"), ("up", "down")]),
)
traj = rt_sim.run()
sys.plot_trajectory(traj)
