#pragma once
#include "config.hpp"
#include "processing.hpp"
#include "flat.hpp"

struct TorqueLimits {
    float torque_command(const Vehicle& veh, float torque_request, float omega_motor) const;
    float calculate_torque(const Vehicle& veh, float tps_pct, float omega_motor, float pack_voltage, bool corrected_current_limiter) const;
    float pack_voltage(const Vehicle& veh, float motor_torque, float omega_motor) const;
    float voltage_limited_torque(const Vehicle& veh, float motor_torque, float omega_motor) const;
};

struct InverterProcessing {
    // discrete components
    ZOH receive_rate;
    ZOH transmit_rate;
    RateLimiter inverter_slew;
    DiscreteDelay actuation_deadtime;

    // sub ODEs
    LowpassOrder1 actuation_lag;
    LowpassOrder1 resolver_lag;

    template <Kind K>
    struct Vars {
        LowpassOrder1::Vars<K> actuation_lag;
        LowpassOrder1::Vars<K> resolver_lag;
    };

    using State = Vars<Kind::State>;
    using Derivative = Vars<Kind::Derivative>;
    static_assert(flat_size<State> > 0);

    InverterProcessing(const Vehicle& veh, double step_size);
    
    // NOTE: this is stateful, it must be called prior to RK4 evaluations then passed in
    float torque_inverter(float torque_command, float t);

    // NOTE: this is stateful, it must be called prior to RK4 evaluations then passed in
    float resolver_readout(float omega_motor, float t);

    float motor_torque(const State& x) const;
    float resolver_speed(const State& x) const;
    Derivative derivatives(float torque_inverter, float omega_motor, const State& x) const;
};