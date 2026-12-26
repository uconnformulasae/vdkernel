#include "dynamics.hpp"

WeightTransfer::WeightTransfer(const ConfigVehicle& veh) : elastic_lag(veh.suspension.weight_transfer_tau) {}

float WeightTransfer::Fz_total_transferred(const ConfigVehicle& veh, float a_body) const {
    auto& sp = veh.suspension;
    return (sp.total_mass*a_body*sp.cg_height)/sp.frame_wheelbase;
}

float WeightTransfer::WeightTransfer::Fz_transferred_elastic(const ConfigVehicle& veh, float a_body) const {
    auto& sp = veh.suspension;
    return Fz_total_transferred(veh, a_body) * sp.weight_transfer_lagged_fraction;
}

float WeightTransfer::Fz_transferred_instant(const ConfigVehicle& veh, float a_body) const {
    auto& sp = veh.suspension;
    return Fz_total_transferred(veh, a_body) * sp.weight_transfer_instant_fraction;
}

float WeightTransfer::Fz_rear_weight(const ConfigVehicle& veh, float a_body, const State& x) const {
    auto& sp = veh.suspension;
    auto g = sp.gravity_acceleration;
    auto m = sp.total_mass;

    auto rear_weight = m * g * sp.weight_distribution_rear;
    auto instant_transfer = Fz_transferred_instant(veh, a_body);
    return rear_weight + instant_transfer + x.elastic_lag.output;
}

WeightTransfer::Derivative WeightTransfer::derivatives(const ConfigVehicle& veh, float a_body, const State& x) const {
    return {
        .elastic_lag = elastic_lag.derivatives(Fz_transferred_elastic(veh, a_body), x.elastic_lag)
    };
}

float AeroEffects::Fx_drag(const ConfigVehicle& veh, float v_body) const {
    auto& ao = veh.aero;
    const float q_signed = 0.5*ao.air_density*v_body*std::abs(v_body);
    return q_signed*ao.drag_coefficient*ao.frontal_area;
}

float AeroEffects::Fz_down(const ConfigVehicle& veh, float v_body) const {
    auto& ao = veh.aero;
    const float q_pos = 0.5*ao.air_density*v_body*v_body;
    return q_pos*ao.downforce_coefficient*ao.frontal_area;
}

RearAxle::Derivative RearAxle::derivatives(const ConfigVehicle& veh, float T_motor, float Fx_axle, const State& x) const {
    auto& pt = veh.powertrain;

    // Motor and rear wheel acceleration in mass-spring-mass system

    // reflect to wheel side
    float omega_motor_wheelside = x.omega_motor / pt.gear_ratio;
    float omega_rear_wheelside = x.omega_rear;

    // reaction torque from the shafts at the wheel side
    // mass-spring-mass system with damping
    float omega_twist=omega_motor_wheelside - omega_rear_wheelside;
    float T_shaft  = pt.shaft_stiffness*x.theta_twist + pt.shaft_damping*omega_twist;

    // NOTE: rolling resistance is accounted for in body acceleration as a single 4 wheel lumped value
    // under acceleration rotor sees:
    // positive driving torque from the motor
    // resistive reaction torque through shafts
    float dir=std::tanh((T_motor * x.omega_motor) / 20);
    float eta=std::pow(pt.gearbox_efficiency, -dir);
    float alpha_motor_wheelside = (pt.gear_ratio*T_motor - T_shaft*eta)/pt.rotor_inertia_wheelside;

    // under acceleration wheel sees:
    // positive driving torque through shafts
    // resistive reaction torque from road pushing back against tire
    float alpha_rear_wheelside=(T_shaft - pt.wheel_radius * Fx_axle)/(2*pt.wheel_inertia);

    float alpha_motor = alpha_motor_wheelside * pt.gear_ratio;
    float alpha_rear = alpha_rear_wheelside;

    return {
        .omega_motor = alpha_motor,
        .omega_rear = alpha_rear,
        .theta_twist = omega_twist,
        .theta_motor = x.omega_motor,
        .theta_rear = x.omega_rear
    };
}

float VehicleBody::m_eff(const ConfigVehicle& veh) const {
    auto& ss = veh.suspension;
    auto& pt = veh.powertrain;

    // effective mass including the two undriven front wheels
    // since it takes energy to spin them rotationally
    return ss.total_mass + (2 * pt.wheel_inertia)/(pt.wheel_radius*pt.wheel_radius);
}

float VehicleBody::a_body(const ConfigVehicle& veh, float v_body, float Fx_axle, float Fz_down, float Fx_drag) const {
    auto ss = veh.suspension;
    auto pt = veh.powertrain;

    // differentiable tanh smoothsign
    float F_roll=ss.rolling_resistance*(ss.total_mass*ss.gravity_acceleration+Fz_down)*std::tanh(v_body/0.1f);

    return (Fx_axle - F_roll - Fx_drag)/m_eff(veh);
}

VehicleBody::Derivative VehicleBody::derivatives(float a_body, const State& x) const {
    // purely kinematic integration chain: acceleration -> velocity -> position
    return {
        .v_body = a_body,
        .x_body = x.v_body
    };
}
