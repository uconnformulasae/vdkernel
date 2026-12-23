#include "sensors.hpp"
#include "config.hpp"
#include <numbers>
#include <cmath>
#include <cstdint>

// NOTE: this is stateful, it must be called prior to RK4 evaluations then passed in
float WheelEncoder::omega_front_est(const Vehicle& veh, double theta_front, double t) {
    const double step_size = 2.0 * std::numbers::pi / veh.sensors.encoder_ppr;

    if (!initialized) {
        t_prev = t;
        pos_prev = theta_front;
        cnt_last = 0;
        pos_next_edge = theta_front + step_size;
        omega_last = 0.0;
        initialized = true;
    }

    const double t_delta = t - t_prev;

    while (t_delta > 0 && theta_front >= pos_next_edge) {
        const double t_edge = t_prev + (pos_next_edge - pos_prev) / (theta_front - pos_prev) * t_delta;
        const auto cnt = static_cast<std::int64_t>(std::floor(t_edge / 1e-6));
        const double period_meas = (cnt - cnt_last) * 1e-6;

        omega_last = step_size / period_meas;
        cnt_last = cnt;
        pos_next_edge += step_size;
    }

    pos_prev = theta_front;
    t_prev = t;

    return static_cast<float>(omega_last);
}

MotorResolver::MotorResolver(const Vehicle& veh) {
    auto& ct = veh.controller;
    auto& pt = veh.powertrain;

    a = std::exp(-pt.inverter_transmit_period/ct.resolver_compensator_tau);
    af = std::exp(-pt.inverter_transmit_period/0.01);
    k  = (1.0 - af) / (1.0 - a);
}

float MotorResolver::omega_rear_est(const Vehicle& veh, double omega_motor_meas) {
    // lead compensator

    if (!initialized) {
        omega_motor_hat = omega_motor_meas;
        omega_motor_prev = omega_motor_meas;

        initialized = true;
    }

    omega_motor_hat = af * omega_motor_hat + k * (omega_motor_meas - a * omega_motor_prev);
    omega_motor_prev = omega_motor_meas;
    return omega_motor_hat;
}

SensorProcessing::SensorProcessing(const Vehicle& veh) : motor_resolver(veh) {

}