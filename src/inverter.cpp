#include "inverter.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

float TorqueLimits::torque_command(const Vehicle& veh, float torque_request, float omega_motor) const {
    auto& pt = veh.powertrain;

    // torque limited by q axis current limit in inverter tune
    float current_limited_torque = pt.iq_limit * pt.motor_kt;

    // torque limited by inverter speed limit (derate linear ramp to zero)
    float rpm   = omega_motor*60/(2*std::numbers::pi);
    float w0    = pt.motor_speed_limit;
    float ramp  = (1.5*w0 - rpm) / (0.5*w0);
    float speed_limited_torque = pt.motor_torque_limit * std::clamp(ramp, 0.0f, 1.0f);
    
    // torque limited by electrical power T*omega <= 80kW
    float power_limited_torque = pt.nominal_power_ratio * pt.power_limit/std::max(std::abs(omega_motor), 0.5f);

    return std::min({
        torque_request, 
        current_limited_torque,
        speed_limited_torque,
        power_limited_torque
    });
}

float TorqueLimits::calculate_torque(
    const Vehicle& veh,
    float tps_pct, 
    float omega_motor, 
    float pack_voltage,
    bool corrected_current_limiter
) const {
    auto& pt = veh.powertrain;
    float rpm   = omega_motor*60/(2*std::numbers::pi);

    if (corrected_current_limiter) {
        // BMS discharge limit modified from LVCU to correctly handle current limit
        float bms_limited_torque = std::min(220.0f, pt.nominal_power_ratio * pack_voltage * pt.bms_disch_lim / std::max(230.4f, 2*std::numbers::pi_v<float>/60.0f * rpm));
        
        return torque_command(veh, bms_limited_torque * tps_pct, omega_motor);
    } else {
        float bms_limited_torque = std::min(220.0f, 420.0f * pt.bms_disch_lim / std::max(230.4f, 0.1076f * rpm));
        return torque_command(veh, bms_limited_torque * tps_pct, omega_motor);
    }
}

// pack voltage under load, solves V = V0 - R*P/V
float TorqueLimits::pack_voltage(const Vehicle& veh, float motor_torque, float omega_motor) const {
    auto& pt = veh.powertrain;
    float V0 = pt.initial_battery_voltage;
    float pack_power = motor_torque * omega_motor / pt.nominal_power_ratio;

    // negative discriminant means more power than the pack can deliver
    // so we hold at the V0/2 max power point
    float disc = V0*V0 - 4*pt.series_resistance*pack_power;
    return 0.5f * (V0 + std::sqrt(std::max(disc, 0.0f)));
}

// TODO_ME: understand this
// largest torque the inverter can make at this speed with the d-axis current at its limit
// NOTE: motor_torque must be the lagged torque state, not the torque being limited.
// iterating torque -> sag -> limit algebraically diverges above ~5000 RPM
float TorqueLimits::voltage_limited_torque(const Vehicle& veh, float motor_torque, float omega_motor) const {
    auto& pt = veh.powertrain;

    float omega_elec   = pt.pole_pairs * std::abs(omega_motor);
    float flux_linkage = pt.motor_kt / (1.5f * pt.pole_pairs);
    float V_phase_max  = pt.voltage_utilization * pack_voltage(veh, motor_torque, omega_motor) / std::numbers::sqrt3_v<float>;

    // steady state dq voltages with id = -id_limit:
    //   vd = vd0 - omega_elec*Lq*iq
    //   vq = vq0 + R*iq
    // then solve vd^2 + vq^2 = V_phase_max^2 for the larger iq
    float R   = pt.motor_phase_resistance;
    float XLq = omega_elec * pt.motor_lq;
    float vd0 = -R * pt.id_limit;
    float vq0 = omega_elec * (flux_linkage - pt.motor_ld * pt.id_limit);

    float a = R*R + XLq*XLq;
    float b = R*vq0 - XLq*vd0; // half of the linear coefficient
    float c = vd0*vd0 + vq0*vq0 - V_phase_max*V_phase_max;

    // back EMF alone uses all of the voltage
    if (c >= 0) {
        return 0;
    }

    // same as (-b + sqrt(b^2 - a*c))/a, but well behaved when a is tiny near standstill
    float iq = -c / (b + std::sqrt(b*b - a*c));

    // reluctance torque is ignored so torque stays Iq*motor_kt like the logs (Ld and Lq are within 4%)
    return iq * pt.motor_kt;
}

InverterProcessing::InverterProcessing(
    const Vehicle& veh,
    double step_size
) :
    receive_rate(veh.powertrain.inverter_receive_period, step_size, 0),
    speed_zoh(veh.powertrain.inverter_transmit_period, step_size, 0),
    angle_zoh(veh.powertrain.inverter_transmit_period, step_size, 0),
    inverter_slew(veh.powertrain.torque_rate_limit, -veh.powertrain.torque_rate_limit, 0),
    actuation_deadtime(veh.powertrain.inverter_request_deadtime, 0, step_size),
    torque_actuation_lag(veh.powertrain.inverter_torque_tau),
    resolver_speed_lag(veh.sensors.resolver_filter_tau) {
}

// NOTE: this is stateful, it must be called prior to RK4 evaluations then passed in
float InverterProcessing::torque_inverter(float torque_command, float t, int step) {
    float torque_after_zoh = receive_rate.zoh(torque_command, step);
    float torque_after_slew = inverter_slew.slew(torque_after_zoh, t);
    float torque_after_deadtime = actuation_deadtime.update(torque_after_slew);
    return torque_after_deadtime;
}

float InverterProcessing::motor_torque(const State& x) const {
    return x.actuation_torque.output;
}

// NOTE: this is stateful, it must be called prior to RK4 evaluations then passed in
float InverterProcessing::resolver_speed(const State& x, int step) {
    float omega_motor = x.resolver_speed.output;
    float readout_after_zoh = speed_zoh.zoh(omega_motor, step);
    return readout_after_zoh;
}

// NOTE: this is stateful, it must be called prior to RK4 evaluations then passed in
float InverterProcessing::resolver_angle(const State& x, int step) {
    constexpr double two_pi = 2.0 * std::numbers::pi;
    const float angle = x.resolver_angle;

    return angle_zoh.zoh(angle - two_pi * std::floor(angle / two_pi), step);
}

InverterProcessing::Derivative InverterProcessing::derivatives(const Vehicle& veh, float torque_inverter, float omega_motor, const State& x) const {
    return {
        .actuation_torque = torque_actuation_lag.derivatives(torque_inverter, x.actuation_torque),
        .resolver_speed = resolver_speed_lag.derivatives(omega_motor, x.resolver_speed),
        .resolver_angle = omega_motor * veh.powertrain.pole_pairs
    };
}
