import sys
sys.path.append("build")
import pyvdlib
#import matplotlib.pyplot as plt

veh=pyvdlib.load_vehicle("config/vehicle_logs.toml")
entries=pyvdlib.load_log("data/sim-replays/trimmed/trim_727.csv")
options=pyvdlib.ReplayOptions(False, False, False, False, 0.0005, 7)
results=pyvdlib.replay_log(veh, pyvdlib.ReplayInput(options, entries))

print(results.t_75m)