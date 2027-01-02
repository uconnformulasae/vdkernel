#include "plant.hpp"
#include "sensors.hpp"
#include <algorithm>

PlantModel::PlantModel(const ConfigVehicle& veh, double step_size) : tire_model(compute_pacejka(veh)), sensor_processing(veh), inverter_processing(veh, step_size), weight_transfer(veh) {

}

PlantModel::Derivative PlantModel::derivatives(const ConfigVehicle& veh, float torque_inverter, const State& x, bool drive_from_torque, float mu_scale) const {
    auto& pt = veh.powertrain;
    auto& tr = veh.tires;

    float T_motor = 0;
    
    if (drive_from_torque) {
        T_motor = torque_inverter;
    } else {
        T_motor = x.inverter_processing.actuation_torque.output;
    }   

    float omega_motor = x.rear_axle.omega_motor;
    float T_drag  = pt.driveline_drag * std::tanh(omega_motor / 5.0f);
    float T_shaft = pt.shaft_torque_scale * T_motor - T_drag;
    
    // okay this is kind of a lot:
    // this solves the algebraic loop on a_body directly
    // a_body -> Fz -> Fx -> a_body
    // Fz = F0 + k*a
    // Fx = D*Fz*(p - q*Fz)
    // m*a = Fx + m*a_coast
    // then solve simultaneously for Fz, Fx, a

    const float v_body = x.vehicle_body.v_body;
    const float Fz_down = aero_effects.Fz_down(veh, v_body);
    const float Fx_drag = aero_effects.Fx_drag(veh, v_body);
    const float kappa = tire_relaxation.kappa(veh, x.tire_relaxation);
    const float mu_eff = tire_model.mu_at(veh, kappa, mu_scale);
    
    // effective mass including the two undriven wheel inertias
    const double m_eff = vehicle_body.m_eff(veh);

    // already-settled weight transfer + downforce
    // together with k*a (Fz_transferred_instant), it adds to total Fz
    const double F0 = weight_transfer.Fz_rear_weight(veh, 0.0f, x.weight_transfer) + Fz_down * veh.aero.downforce_distribution_rear;
    
    // would like a better way to do this, `a`=1 here isn't a guess
    // it's to grab a constant where k*a=Fz_transferred_instant so we can
    // multiply by `a` to get `Fz_transferred_instant` once we solve for it
    const double k = weight_transfer.Fz_transferred_instant(veh, 1.0f);
    
    // tire load sensitivity model and grip scaling
    // including the two tire split
    const double D = tr.tire_mu_peak * mu_eff;
    const double p = 1.0 + tr.tire_load_sens;
    const double q = tr.tire_load_sens / (2.0 * tr.tire_nominal_Fz);

    // cute trick to let us compute all forces *except* the tire force
    // so we can split m*a=Fx_tires+m*a_coast
    const double a_coast = vehicle_body.a_body(veh, v_body, 0.0f, Fz_down, Fx_drag);

    // solving this system gives a quadratic
    // A*a^2 + B*a - C = 0
    const double A = D*q*k*k;
    const double B = m_eff - D*k*(p - 2.0*q*F0);
    const double C = D*F0*(p - q*F0) + m_eff*a_coast;
    const double disc = B*B + 4.0*A*C;

    if (B <= 0.0 || disc < 0.0) {
        throw std::runtime_error("no valid solution for body acceleration");
    }

    // written this way so A = 0 (no load sensitivity or no slip) doesn't divide by zero
    // same as quadratic formula
    float a_body = 2.0*C / (B + std::sqrt(disc));

    const float Fz_axle = F0 + k*a_body;

    if (Fz_axle <= 0.0f) {
        // we not on the ground anymore gang
        // blame aero
        a_body = a_coast;
    }

    const float Fx_axle = tire_model.Fx_axle(veh, mu_eff, Fz_axle);
    const float omega_rear = x.rear_axle.omega_rear;

    return {
        .inverter_processing = inverter_processing.derivatives(veh, torque_inverter, omega_motor, x.inverter_processing),
        .weight_transfer = weight_transfer.derivatives(veh, a_body, x.weight_transfer),
        .tire_relaxation = tire_relaxation.derivatives(veh, v_body, omega_rear, x.tire_relaxation),
        .rear_axle = rear_axle.derivatives(veh, T_shaft, Fx_axle, x.rear_axle),
        .vehicle_body = vehicle_body.derivatives(a_body, x.vehicle_body)
    };
}

float PlantModel::torque_inverter(const ConfigVehicle& veh, float t, int step, float torque_request, const State& x) {
    auto& pt = veh.powertrain;
    float omega_motor = x.rear_axle.omega_motor;
    float T_motor = x.inverter_processing.actuation_torque.output;
    float torque_command = torque_limits.torque_command(veh, torque_request, omega_motor);
    float torque_inverter = inverter_processing.torque_inverter(torque_command, t, step);

    // applied after processing chain since it limits actuation, not requests
    float voltage_limit = torque_limits.voltage_limited_torque(veh, T_motor, omega_motor);

    return std::min(torque_inverter, voltage_limit);
}
