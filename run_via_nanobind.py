import sys
sys.path.append("build")
import pyvdlib
import matplotlib.pyplot as plt
import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

veh=pyvdlib.load_vehicle("config/vehicle_predictions.toml")
entries=pyvdlib.load_log("data/sim-replays/trimmed/trim_727.csv")
options=pyvdlib.ReplayOptions(False, False, False, False, False, 0.0005, 7)
results=pyvdlib.replay_log(veh, pyvdlib.ReplayInput(options, entries))

ts=np.array([entry.t for entry in results.entries])
RPMs=np.array([entry.RPM_lagged for entry in results.entries])
accels=np.array([entry.a_body for entry in results.entries])
kappas=np.array([entry.tire_kappa for entry in results.entries])
Ps=np.array([entry.P_electrical for entry in results.entries])

# 10 samples at 100Hz = 100ms
violated_80kW_limit = np.any(np.all(sliding_window_view(Ps > 80000, 10), axis=-1))


fig, axs = plt.subplots(2, 2)

axs[0, 0].plot(ts, RPMs, label="Sim RPM")
axs[0, 0].set_xlabel("Time (s)")
axs[0, 0].set_ylabel("RPM (rpm)")
axs[0, 0].legend()

axs[0, 1].plot(ts, accels, label="Sim Accel")
axs[0, 1].set_xlabel("Time (s)")
axs[0, 1].set_ylabel("Acceleration (m/s^2)")
axs[0, 1].legend()

axs[1, 0].plot(ts, kappas*100.0, label="Sim Slip Ratio")
axs[1, 0].set_xlabel("Time (s)")
axs[1, 0].set_ylabel("Slip Ratio (%)")
axs[1, 0].legend()

axs[1, 1].plot(ts, Ps/1000.0, label="Sim Accumulator Discharge")
axs[1, 1].axhline(y=80, color='red', linestyle='--', linewidth=1.5, label='80kW Power Limit')
axs[1, 1].set_xlabel("Time (s)")
axs[1, 1].set_ylabel("Power (kW)")
axs[1, 1].legend()
axs[1, 1].text(
    0.7, 0.95,                        # 5% from left, 95% from bottom
    f"""
        Initial Accumulator Voltage: {veh.powertrain.initial_battery_voltage}V
        Iq Limit: {veh.powertrain.iq_limit}A
        Iq Limit: {veh.powertrain.id_limit}A
        80kW Rule Violated: {violated_80kW_limit}
    """,
    transform=axs[1, 1].transAxes,            # Use relative axes coordinates
    fontsize=8,
    verticalalignment='top',           # Anchor from the top of the text box
)


print("Violated 80kW limit:", violated_80kW_limit)
print("75m time:", results.t_75m)

plt.show()