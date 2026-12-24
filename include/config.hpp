#pragma once
#include <string>

struct Suspension {
    float total_mass = 0; // kg, car and driver
    float cg_height = 0; // m, center of gravity height
    float rolling_resistance = 0; // unitless, rolling resistance coefficient
    float frame_wheelbase = 0; // m, distance from front to rear wheels
    float weight_distribution_front = 0; // ratio, front weight percentage [minor uncertainty]
    float weight_distribution_rear = 0; // ratio, rear weight percentage
    float gravity_acceleration = 0; //m/s^2, proper acceleration stationary on a flat surface
    float weight_transfer_tau = 0; // s, first order lag on elastic weight transfer [high uncertainty]
    float weight_transfer_instant_fraction = 0; // ratio, proportion of geometric (instantaneous) weight transfer. scales with anti-squat
    float weight_transfer_lagged_fraction = 0; // ratio, proportion of elastic (lagged) weight transfer
};

struct Powertrain {
    float gear_ratio = 0; // ratio, gear ratio
    float rotor_inertia = 0; // kg*m^2, Emrax 228 medium voltage rotor inertia
    float wheel_inertia = 0; // kg*m^2, per wheel inertia estimate [moderate uncertainty?]
    float rotor_inertia_wheelside = 0; // kg*m^2, rotor inertia reflected to the wheel
    float wheel_radius = 0; // m, unloaded wheel radius, loaded probably slightly smaller (critical for LC)
    float motor_kt = 0; // Nm/A, Emrax 228 0.75 Nm/Arms converted to Nm/A peak then scaled down ~4// to match launch logs
    float motor_ld = 0; // H, d-axis inductance from Emrax 228 datasheet
    float motor_lq = 0; // H, q-axis inductance from Emrax 228 datasheet
    float motor_phase_resistance = 0; // Ohms, phase resistance at 25C from Emrax 228 datasheet
    float shaft_torque_scale = 0; // unitless, empirical Kt scale factor, car mass dependent [minor uncertainty]
    float driveline_drag = 0; // zero-torque driveline drag referred to the motor shaft, car mass dependent [minor uncertainty]
    float nominal_power_ratio = 0; // unitless, (Iq * motor_kt * omega) / pack power, measured from 6013 logs using Pack_Current [minor uncertainty]
    float gearbox_efficiency = 0; // unitless, mechanical efficiency between motor and contact patch
    float motor_torque_limit = 0; // Nm, inverter torque cap [tunable]
    float motor_speed_limit = 0; // RPM, max RPM before inverter slews to 0 torque [tunable]
    float motor_overspeed_limit = 0; // RPM, RPM at which 0 torque is forced by the inverter
    float inverter_torque_tau = 0; // s, First order lag on torque command [high uncertainty]
    float inverter_request_deadtime = 0; // s, The pure deadtime between torque request and actuation [high uncertainty]
    float torque_rate_limit = 0; // Nm/s, torque slew rate [tunable]
    float inverter_receive_period = 0; // s, Inverter CAN RX period, always 3ms for Cascadia CM200DX
    float inverter_transmit_period = 0; // s, Inverter CAN TX period [tunable]
    float iq_limit = 0; // A, q-axis current limit [tunable]
    float id_limit = 0; // A, d-axis (field weakening) current [tunable]
    float pole_pairs = 0; // count, inverter pole pairs
    float bms_disch_lim = 0; // A, BMS current limit, an LVCU code bug causes it to stay fixed at 125A
    float voltage_utilization = 0; // ratio, the percentage of the pack voltage the motor can use (fit to logs) [minor uncertainty]
    float initial_battery_voltage = 0; // V, initial battery voltage
    float series_resistance = 0; // Ohms, lumped pack resistance 100 series 4 parallel
    float nominal_soc = 0; // ratio, nominal state-of-charge percentage
    float power_limit = 0; // Watts, 80kW rules-mandated limit
    float driveline_freq_locked = 0; // Hz, driveline torsional mode with wheel locked [high uncertainty]
    float driveline_zeta_locked = 0; // ratio, structural damping ratio with wheel locked [high uncertainty]
    float driveline_angular_freq = 0; // rad/s, the angular locked wheel driveline frequency
    float shaft_stiffness = 0; // Nm/rad, shaft stiffness at the wheel side
    float shaft_damping = 0; // Nm*s/rad, damping at the wheel side
};

struct Tires {
    float tire_mu_peak = 0; // ratio, mu at optimal slip ratio [high uncertainty]
    float tire_kappa_peak = 0; // ratio, slip ratio at which peak tractive force is generated [high uncertainty]
    float tire_falloff_tail = 0; // ratio, force at large slip divided by peak force [high uncertainty]
    float tire_load_sens = 0; // ratio, drop in mu per unit of normalized load [high uncertainty]
    float tire_relaxation_length = 0; // m, relaxation length of the tires that determines lag on force output [high uncertainty]
    float tire_nominal_Fz = 0; // N, nominal normal force on tire from the donor TTC data
    float tire_curvature_coefficient = 0; // unitless, curvature coefficient [high uncertainty]
};

struct Pacejka {
    float B = 0;
    float C = 0;
    float E = 0;
};

struct Aero {
    float downforce_distribution_front = 0; // ratio, The percentage of downforce distributed to the front
    float downforce_distribution_rear = 0; // ratio, The percentage of downforce distributed to the rear
    float drag_coefficient = 0; // m^2, drag coefficient equivalent to CdA
    float downforce_coefficient = 0; // m^2, downforce coefficient equivalent to -ClA
    float air_density = 0; // kg/m^3, calibrated from log
    float frontal_area = 0; // m^2, the frontal area (implies drag and downforce coeff equal to CdA, -ClA)
};

struct Sensors {
    float encoder_ppr = 0; // count, number of teeth on front wheel encoders. subject to change
    float encoder_tooth_error_stddev = 0;
    float encoder_seed = 0;
    float resolver_rpm_resolution = 0; // count, smallest RPM resolver can report
    float resolver_filter_tau = 0; // s, time constant of filtering on reported resolver RPM [high uncertainty]
    float accel_bias_mean = 0; // m/s^2, mean of the per-run random constant accelerometer bias [minor uncertainty]
    float accel_bias_stddev = 0; // m/s^2, stddev of the per-run random constant accelerometer bias [minor uncertainty]
    float accel_reading_stddev = 0; // m/s^2, stddev of the accelerometer reading noise [moderate uncertainty]
    float accel_overread_mean = 0; // m/s^2, log observed over-reading of IMU under hard launch [moderate uncertainty]
    float accel_overread_stddev = 0; // m/s^2, [major uncertainty]
    float controller_period = 0; // s, controller period matched with max inverter command rate
};

struct Controller {
    float pi_kp = 0;
    float pi_ki = 0;
    float pi_fade_slope = 0;
    float pi_enable_speed = 0;
    float pi_kappa_target = 0;
    float pi_minimum_slip_speed = 0;
    float ff_ramp_rate = 0;
    float ff_settle_tau = 0;
    float ff_nominal_mu = 0;
    float resolver_compensator_tau = 0;
    float resolver_compensator_tauf = 0;
};

struct Vehicle {
    Suspension suspension{};
    Powertrain powertrain{};
    Tires tires{};
    Aero aero{};
    Sensors sensors{};
    Controller controller{};
};

Vehicle load_vehicle(const std::string& path);
void recompute_derived(Vehicle& veh);
void verify_config(const Vehicle& veh);