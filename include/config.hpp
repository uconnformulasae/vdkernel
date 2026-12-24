#pragma once
#include <string>

struct Suspension {
    float total_mass; // kg, car and driver
    float cg_height; // m, center of gravity height
    float rolling_resistance; // unitless, rolling resistance coefficient
    float frame_wheelbase; // m, distance from front to rear wheels
    float weight_distribution_front; // ratio, front weight percentage [minor uncertainty]
    float weight_distribution_rear; // ratio, rear weight percentage
    float gravity_acceleration; //m/s^2, proper acceleration stationary on a flat surface
    float weight_transfer_tau; // s, first order lag on elastic weight transfer [high uncertainty]
    float weight_transfer_instant_fraction; // ratio, proportion of geometric (instantaneous) weight transfer. scales with anti-squat
    float weight_transfer_lagged_fraction; // ratio, proportion of elastic (lagged) weight transfer
};

struct Powertrain {
    float gear_ratio; // ratio, gear ratio
    float rotor_inertia; // kg*m^2, Emrax 228 medium voltage rotor inertia
    float wheel_inertia; // kg*m^2, per wheel inertia estimate [moderate uncertainty?]
    float rotor_inertia_wheelside; // kg*m^2, rotor inertia reflected to the wheel
    float wheel_radius; // m, unloaded wheel radius, loaded probably slightly smaller (critical for LC)
    float motor_kt; // Nm/A, Emrax 228 0.75 Nm/Arms converted to Nm/A peak then scaled down ~4// to match launch logs
    float motor_ld; // H, d-axis inductance from Emrax 228 datasheet
    float motor_lq; // H, q-axis inductance from Emrax 228 datasheet
    float motor_phase_resistance; // Ohms, phase resistance at 25C from Emrax 228 datasheet
    float shaft_torque_scale; // unitless, empirical Kt scale factor, car mass dependent [minor uncertainty]
    float driveline_drag; // zero-torque driveline drag referred to the motor shaft, car mass dependent [minor uncertainty]
    float nominal_power_ratio; // unitless, (Iq * motor_kt * omega) / pack power, measured from 6013 logs using Pack_Current [minor uncertainty]
    float gearbox_efficiency; // unitless, mechanical efficiency between motor and contact patch
    float motor_torque_limit; // Nm, inverter torque cap [tunable]
    float motor_speed_limit; // RPM, max RPM before inverter slews to 0 torque [tunable]
    float motor_overspeed_limit; // RPM, RPM at which 0 torque is forced by the inverter
    float inverter_torque_tau; // s, First order lag on torque command [high uncertainty]
    float inverter_request_deadtime; // s, The pure deadtime between torque request and actuation [high uncertainty]
    float torque_rate_limit; // Nm/s, torque slew rate [tunable]
    float inverter_receive_period; // s, Inverter CAN RX period, always 3ms for Cascadia CM200DX
    float inverter_transmit_period; // s, Inverter CAN TX period [tunable]
    float iq_limit; // A, q-axis current limit [tunable]
    float id_limit; // A, d-axis (field weakening) current [tunable]
    float pole_pairs; // count, inverter pole pairs
    float bms_disch_lim; // A, BMS current limit, an LVCU code bug causes it to stay fixed at 125A
    float voltage_utilization; // ratio, the percentage of the pack voltage the motor can use (fit to logs) [minor uncertainty]
    float initial_battery_voltage; // V, initial battery voltage
    float series_resistance; // Ohms, lumped pack resistance 100 series 4 parallel
    float nominal_soc; // ratio, nominal state-of-charge percentage
    float power_limit; // Watts, 80kW rules-mandated limit
    float driveline_freq_locked; // Hz, driveline torsional mode with wheel locked [high uncertainty]
    float driveline_zeta_locked; // ratio, structural damping ratio with wheel locked [high uncertainty]
    float driveline_angular_freq; // rad/s, the angular locked wheel driveline frequency
    float shaft_stiffness; // Nm/rad, shaft stiffness at the wheel side
    float shaft_damping; // Nm*s/rad, damping at the wheel side
};

struct Tires {
    float tire_mu_peak; // ratio, mu at optimal slip ratio [high uncertainty]
    float tire_kappa_peak; // ratio, slip ratio at which peak tractive force is generated [high uncertainty]
    float tire_falloff_tail; // ratio, force at large slip divided by peak force [high uncertainty]
    float tire_load_sens; // ratio, drop in mu per unit of normalized load [high uncertainty]
    float tire_relaxation_length; // m, relaxation length of the tires that determines lag on force output [high uncertainty]
    float tire_nominal_Fz; // N, nominal normal force on tire from the donor TTC data
    float tire_curvature_coefficient; // unitless, curvature coefficient [high uncertainty]
};

struct Pacejka {
    float B;
    float C;
    float E;
};

struct Aero {
    float downforce_distribution_front; // ratio, The percentage of downforce distributed to the front
    float downforce_distribution_rear; // ratio, The percentage of downforce distributed to the rear
    float drag_coefficient; // m^2, drag coefficient equivalent to CdA
    float downforce_coefficient; // m^2, downforce coefficient equivalent to -ClA
    float air_density; // kg/m^3, calibrated from log
    float frontal_area; // m^2, the frontal area (implies drag and downforce coeff equal to CdA, -ClA)
};

struct Sensors {
    float encoder_ppr; // count, number of teeth on front wheel encoders. subject to change
    float encoder_tooth_error_stddev;
    float encoder_seed;
    float resolver_rpm_resolution; // count, smallest RPM resolver can report
    float resolver_filter_tau; // s, time constant of filtering on reported resolver RPM [high uncertainty]
    float accel_bias_mean; // m/s^2, mean of the per-run random constant accelerometer bias [minor uncertainty]
    float accel_bias_stddev; // m/s^2, stddev of the per-run random constant accelerometer bias [minor uncertainty]
    float accel_reading_stddev; // m/s^2, stddev of the accelerometer reading noise [moderate uncertainty]
    float accel_overread_mean; // m/s^2, log observed over-reading of IMU under hard launch [moderate uncertainty]
    float accel_overread_stddev; // m/s^2, [major uncertainty]
    float controller_period; // s, controller period matched with max inverter command rate
};

struct Controller {
    float pi_kp;
    float pi_ki;
    float pi_fade_slope;
    float pi_enable_speed;
    float pi_kappa_target;
    float pi_minimum_slip_speed;
    float ff_ramp_rate;
    float ff_settle_tau;
    float ff_nominal_mu;
    float ff_nominal_mass;
    float resolver_compensator_tau;
};

struct Vehicle {
    Suspension suspension;
    Powertrain powertrain;
    Tires tires;
    Aero aero;
    Sensors sensors;
    Controller controller;
};

Vehicle load_vehicle(std::string_view path);
void recompute_derived(Vehicle& veh);