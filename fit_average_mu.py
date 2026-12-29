import sys
sys.path.append("build")
import pyvdlib
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.optimize import least_squares
import copy

files=[
    "data/sim-replays/trimmed/trim_727.csv",
    "data/sim-replays/trimmed/trim_808.csv",
    "data/sim-replays/trimmed/trim_886.csv",
    "data/sim-replays/trimmed/trim_1190.csv",
    "data/sim-replays/trimmed/trim_1248.csv"
]

veh=pyvdlib.load_vehicle("config/vehicle_logs.toml")
logs=[pd.read_csv(file) for file in files]
entries=[pyvdlib.load_log(file) for file in files]

options=pyvdlib.ReplayOptions(False, False, False, False, False, 0.0005, 10)

def residuals(x):
    mu_peak, falloff_tail, curvature_coeff = x
    
    veh.tires.tire_mu_peak=mu_peak
    veh.tires.tire_falloff_tail=falloff_tail
    veh.tires.tire_curvature_coefficient = curvature_coeff

    error=[]
    for (log, entry) in zip(logs, entries):
        inputs=pyvdlib.ReplayInput(options, entry)
        output=pyvdlib.replay_log(veh, inputs)
        
        RPM_sim=np.array([entry.RPM_lagged for entry in output.entries])
        RPM_logged=log["RPM (rpm)"]

        error.append(np.array(RPM_sim - RPM_logged))

    return np.concatenate(error)

result = least_squares(
    residuals,
    x0=[1.3, 0.85, 0],
    bounds=([0.9, 0.8, -2], [1.7, 0.99, 0.99]),
    diff_step=1e-3,
    verbose=2
)

rmse = np.sqrt(np.mean(result.fun**2))
print(f"Optimized parameters: {result.x}")
print(f"Converged: {result.success}")
print(f"RMSE: {rmse}")