import sys
sys.path.append("build")
import pyvdlib
import matplotlib.pyplot as plt
import numpy as np

veh=pyvdlib.load_vehicle("config/vehicle_logs.toml")
entries=pyvdlib.load_log("data/sim-replays/trimmed/trim_727.csv")
options=pyvdlib.ReplayOptions(False, True, True, True, 0.0005, 7)
results=pyvdlib.replay_log(veh, pyvdlib.ReplayInput(options, entries))

ts=[entry.t for entry in results.entries]
kappas=[entry.tire_kappa for entry in results.entries]
plt.plot(ts, kappas)
plt.show()