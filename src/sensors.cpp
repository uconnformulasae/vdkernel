#include "sensors.hpp"
#include "config.hpp"
#include <format>
#include <numbers>
#include <cmath>
#include <cstdint>
#include <random>
#include <stdexcept>

WheelEncoder::WheelEncoder(
    const ConfigVehicle& veh
) : 
    tooth_spacing(2.0 * std::numbers::pi / veh.sensors.encoder_ppr),
    edge_buffer() 
{
    const auto& sn = veh.sensors;
    std::mt19937 rng(static_cast<std::uint32_t>(sn.encoder_seed));
    std::normal_distribution<double> unit(0.0, 1.0);

    tooth_error.resize(std::round(sn.encoder_ppr));

    for (auto& e : tooth_error) {
        // guards against a degenerate config where tooth error is extremely large
        // which could cause a later edge to be timed before an earlier one
        // when 1 + e[n+1] - e[n] is negative

        // assumes the two front wheels are averaged
        float average_encoder_tooth_error_stddev = sn.encoder_tooth_error_stddev/std::sqrt(2);
        e = std::clamp(average_encoder_tooth_error_stddev * unit(rng), -0.45, 0.45);
    }
}

float WheelEncoder::edge_position(std::int64_t n) const {
    // edge position including tooth spacing error
    return pos_start + (n + tooth_error[n % tooth_error.size()] - tooth_error[0]) * tooth_spacing;
}

// NOTE: this is stateful, it must be called prior to RK4 evaluations then passed in
float WheelEncoder::omega_front_est(const ConfigVehicle& veh, double theta_front, double t) {
    if (!initialized) {
        t_prev = t;
        pos_prev = theta_front;
        pos_start = theta_front;
        omega_last = 0.0;
        initialized = true;
    }

    const double t_delta = t - t_prev;

    while (t_delta > 0 && theta_front >= edge_position(edge_index)) {
        const double pos_edge = edge_position(edge_index);
        const double t_edge = t_prev + (pos_edge - pos_prev) / (theta_front - pos_prev) * t_delta;
        const uint32_t cnt = static_cast<std::uint32_t>(std::floor(t_edge / 1e-6));

        // what would run on the ECU
        const double period_meas = (cnt - cnt_last) * 1e-6;
        edge_buffer[edge_count % N_BUFFER_EDGES] = cnt;
        edge_count++;

        uint32_t k_edges = 1;
        uint32_t k_max = std::min<uint32_t>(edge_count - 1, N_BUFFER_EDGES - 1);

        while (k_edges < k_max && cnt - edge_buffer[(edge_count - 1 - k_edges) % N_BUFFER_EDGES] <= WINDOW_US) {
            k_edges++;
        }

        const uint32_t span = cnt - edge_buffer[(edge_count - 1 - k_edges) % N_BUFFER_EDGES];
        if (span == 0) return 0.0f;           // bad data, flag a fault

        omega_last = k_edges * tooth_spacing / (span * 1e-6f);
        

        // sim bookkeeping
        cnt_last = cnt;
        edge_index++;
    }

    pos_prev = theta_front;
    t_prev = t;

    return static_cast<float>(omega_last);
}

MotorResolver::MotorResolver(const ConfigVehicle& veh) {
    auto& ct = veh.controller;
    auto& pt = veh.powertrain;

    a = std::exp(-pt.inverter_transmit_period/ct.resolver_compensator_tau);
    af = std::exp(-pt.inverter_transmit_period/ct.resolver_compensator_tauf);
    k  = (1.0 - af) / (1.0 - a);
}

float MotorResolver::omega_motor_est(const ConfigVehicle& veh, double omega_motor_meas, bool enable_resolver_compensator) {
    if (!enable_resolver_compensator) {
        return omega_motor_meas;
    }
    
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

SensorProcessing::SensorProcessing(const ConfigVehicle& veh) : front_encoders(veh), motor_resolver(veh) {

}