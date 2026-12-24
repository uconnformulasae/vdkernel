#include "plant.hpp"
#include "sensors.hpp"
#include <algorithm>

PlantModel::PlantModel(const Vehicle& veh, double step_size) : tire_model(compute_pacejka(veh)), sensor_processing(veh), inverter_processing(veh, step_size), weight_transfer(veh) {

}

PlantModel::Derivative PlantModel::derivatives(const Vehicle& veh, float torque_inverter, const State& x, bool drive_from_torque, float mu_scale) const {
    auto& pt = veh.powertrain;

    float T_motor = 0;
    
    if (drive_from_torque) {
        T_motor = torque_inverter;
    } else {
        T_motor = inverter_processing.motor_torque(x.inverter_processing);
    }   

    float omega_motor = x.rear_axle.omega_motor;
    float T_drag  = pt.driveline_drag * std::tanh(omega_motor / 5.0f);
    float T_shaft = pt.shaft_torque_scale * T_motor - T_drag;
    
    float v_body = x.vehicle_body.v_body;
    float Fz_down = aero_effects.Fz_down(veh, v_body);
    float Fx_drag = aero_effects.Fx_drag(veh, v_body);
    float kappa = tire_relaxation.kappa(veh, x.tire_relaxation);

    // 
    auto g = [&](float a_guess) {
        float Fz_axle = weight_transfer.Fz_rear_weight(veh, a_guess, x.weight_transfer) + Fz_down * veh.aero.downforce_distribution_rear;
        float Fx_axle = tire_model.Fx_axle(veh, Fz_axle, kappa, mu_scale);
        return vehicle_body.a_body(veh, v_body, Fx_axle, Fz_down, Fx_drag);
    };

    // fixed-point finder secant method
    // initial guess: loop gain is small
    double a_body = g(0.0f);
    for (int i = 0; i < 8; i++) {
        double error  = g(a_body) - a_body;

        // finite-difference step, m/s^2
        const double h = 1e-4f;
        double delta_error = (g(a_body + h) - g(a_body)) / h - 1.0f;
        double step = error / delta_error;
        a_body -= step;
        if (std::abs(step) < 1e-4f) break;
    }

    // algebraic loop with a_body
    float Fz_axle = weight_transfer.Fz_rear_weight(veh, a_body, x.weight_transfer) + Fz_down * veh.aero.downforce_distribution_rear;
    float Fx_axle = tire_model.Fx_axle(veh, Fz_axle, kappa, mu_scale);

    float omega_rear = x.rear_axle.omega_rear;

    return {
        .inverter_processing = inverter_processing.derivatives(veh, torque_inverter, omega_motor, x.inverter_processing),
        .weight_transfer = weight_transfer.derivatives(veh, a_body, x.weight_transfer),
        .tire_relaxation = tire_relaxation.derivatives(veh, v_body, omega_rear, x.tire_relaxation),
        .rear_axle = rear_axle.derivatives(veh, T_shaft, Fx_axle, x.rear_axle),
        .vehicle_body = vehicle_body.derivatives(a_body, x.vehicle_body)
    };
}

float PlantModel::torque_inverter(const Vehicle& veh, float t, int step, float torque_request, const State& x) {
    auto& pt = veh.powertrain;
    float omega_motor = x.rear_axle.omega_motor;
    float T_motor = inverter_processing.motor_torque(x.inverter_processing);
    float torque_command = torque_limits.torque_command(veh, torque_request, omega_motor);
    float torque_inverter = inverter_processing.torque_inverter(torque_command, t, step);

    // applied after processing chain since it limits actuation, not requests
    float voltage_limit = torque_limits.voltage_limited_torque(veh, T_motor, omega_motor);

    return std::min(torque_inverter, voltage_limit);
}
