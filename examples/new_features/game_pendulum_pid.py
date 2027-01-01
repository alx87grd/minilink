"""Move the target angle of a pendulum with the arrow keys: a sampled PID loop run live."""

from minilink import PID, Pendulum
from minilink.simulation.realtime import PygameInput

########################################################
### The loop: a PID on a clock, around the plant
########################################################

sample_period = 0.05  # [s]

controller = PID(Kp=60.0, Ki=20.0, Kd=15.0)
loop = controller % sample_period @ Pendulum()
loop.plot_diagram()

########################################################
### Real-time game: up and down move the target
########################################################

target_rate = 1.5  # [rad/s]

loop.game(input=PygameInput(mode="rate", rate=target_rate, key_axes=[("up", "down")]))
loop.plot_trajectory()
