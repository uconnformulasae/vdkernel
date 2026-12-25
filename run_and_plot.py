import matplotlib.pyplot as plt
import pandas as pd
import numpy as np
import subprocess
import argparse

parser = argparse.ArgumentParser(description="Replay a launch log through the simulator and plot a comparison")

parser.add_argument("config", help="The vehicle config to use")
parser.add_argument("input", help="The log to replay")
parser.add_argument("output", help="The simulated launch")
parser.add_argument("--drive-from-torque", help="Use Iq*Kt to drive the sim", action="store_true")
parser.add_argument("--enable-launch-control", help="Enable closed-loop launch control", action="store_true")
parser.add_argument("--corrected-current-limiter", help="Use the corrected BMS current limiting code", action="store_true")
parser.add_argument("--disable-resolver-compensator", help="Disable the phase lead compensator for resolver RPM", action="store_true")

args = parser.parse_args()

print("Calling sim...")
result=None

command_args=[
    "./build/vd-kernel.exe",
    args.config,
    args.input,
    args.output,
]

if args.drive_from_torque:
    command_args.append("--drive-from-torque")

if args.enable_launch_control:
    command_args.append("--enable-launch-control")

if args.corrected_current_limiter:
    command_args.append("--corrected-current-limiter")

if args.disable_resolver_compensator:
    command_args.append("--disable-resolver-compensator")

result = subprocess.run(command_args, capture_output=True, text=True)
if result.returncode != 0:
    print("Sim failed:")
    print(result.stderr)
    exit(1)

print("Plotting...")

df_sim=pd.read_csv(args.output)
df_log=pd.read_csv(args.input)

t_passed_staging = df_sim.loc[df_sim['x_body'] > 0.3, 't'].iloc[0]
t_passed_75m_plus_staging = df_sim.loc[df_sim['x_body'] > 75.3, 't'].iloc[0]

print("75m time:", t_passed_75m_plus_staging - t_passed_staging)

fig, axs = plt.subplots(4, 2)

axs[0, 0].plot(df_log["Time (s)"], df_log["RPM (rpm)"], label="Log RPM")
axs[0, 0].plot(df_sim["t"], df_sim["RPM_log"], label="Sim RPM")
axs[0, 0].set_xlabel("Time (s)")
axs[0, 0].set_ylabel("RPM (rpm)")
axs[0, 0].legend()

axs[0, 1].plot(df_log["Time (s)"], (df_log["LateralAcc (g)"]-0.11-0.06)*9.81, label="Log Accel")
axs[0, 1].plot(df_sim["t"], df_sim["a_body"], label="Sim Accel")
axs[0, 1].set_xlabel("Time (s)")
axs[0, 1].set_ylabel("Acceleration (m/s^2)")
axs[0, 1].legend()

axs[1, 0].plot(df_sim["t"], df_sim["kappa"]*100.0, label="Sim Slip Ratio")
axs[1, 0].set_xlabel("Time (s)")
axs[1, 0].set_ylabel("Slip Ratio (%)")
axs[1, 0].legend()

axs[1, 1].plot(df_sim["t"], df_sim["P_electrical"]/1000.0, label="Sim Accumulator Power")
axs[1, 1].axhline(y=80, color='red', linestyle='--', linewidth=1.5, label='80kW Power Limit')
axs[1, 1].set_xlabel("Time (s)")
axs[1, 1].set_ylabel("Power (kW)")
axs[1, 1].legend()

axs[2, 0].plot(df_sim["t"], df_sim["T_driver"], label="Sim Driver Torque")
axs[2, 0].set_xlabel("Time (s)")
axs[2, 0].set_ylabel("Torque (Nm)")
axs[2, 0].legend()

axs[2, 1].plot(df_sim["t"], df_sim["T_controller"], label="Sim Controller Torque")
axs[2, 1].set_xlabel("Time (s)")
axs[2, 1].set_ylabel("Torque (Nm)")
axs[2, 1].legend()

axs[3, 0].plot(df_sim["t"], df_sim["T_ff"], label="Sim Feedforward Torque")
axs[3, 0].set_xlabel("Time (s)")
axs[3, 0].set_ylabel("Torque (Nm)")
axs[3, 0].legend()

axs[3, 1].plot(df_sim["t"], df_sim["T_pi"], label="Sim PI Trim")
axs[3, 1].set_xlabel("Time (s)")
axs[3, 1].set_ylabel("Torque (Nm)")
axs[3, 1].legend()

plt.show()