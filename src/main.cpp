#include <numbers>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <cmath>
#include <cassert>

#include "rapidcsv/rapidcsv.hpp"
#include "argparse/argparse.hpp"
#include "config.hpp"
#include "plant.hpp"
#include "pid.hpp"

// MODELING ASSUMPTIONS:
// diff is effectively locked under launch acceleration
// left and right tires have equal grip
// all wheels have equal rolling resistance
// front wheel velocity is kinematically locked to body velocity
// current loop tracks torque perfectly
// there is no significant noise/delay on the voltage reading used to calculate power limits

// f(t, x) takes a state struct and returns its derivative struct
template<typename F, typename State>
State RK4_step(const F& f, const State& x, double t, double h) {
    auto f_flat = [&f](double t, const Flat<State>& x) -> Flat<State> {
        return flatten(f(t, unflatten<State>(x)));
    };

    Flat<State> x0 = flatten(x);
    Flat<State> k1 = f_flat(t, x0);
    Flat<State> k2 = f_flat(t + 0.5f * h, (x0 + 0.5f * h * k1));
    Flat<State> k3 = f_flat(t + 0.5f * h, (x0 + 0.5f * h * k2));
    Flat<State> k4 = f_flat(t + h, (x0 + h * k3));
    Flat<State> x_next = x0 + (h / 6.0f) * (k1 + 2.0f * k2 + 2.0f * k3 + k4);

    return unflatten<State>(x_next);
}

float compute_feedforward(const Vehicle& veh, double t) {
    auto& ss = veh.suspension;
    auto& pt = veh.powertrain;
    auto& ct = veh.controller;
    
    float mu_est=ct.ff_nominal_mu;

    float Wr = ss.total_mass * ss.gravity_acceleration * ss.weight_distribution_rear;
    float F = (mu_est * Wr)/(1 - mu_est * ss.cg_height/ss.frame_wheelbase);
    
    float k = 1; // safety scale factor for feedforward
    
    float T_hold = ((k * F * pt.wheel_radius) / (pt.gear_ratio * pt.gearbox_efficiency) + pt.driveline_drag) / pt.shaft_torque_scale;; // fixed point traction limited torque
    float T_rate=ct.ff_ramp_rate;
    float T_tau  = ct.ff_settle_tau;   // settling time constant for asymptotic approach
    
    float T_knee = std::max(T_hold - T_rate*T_tau, 0.0f); // force a matching slope to avoid kinks
    float t_knee = T_knee / T_rate;

    if (t < 0){
        return 0;
    } else if (t < t_knee) {
        return T_rate * t;
    } else {
        return T_hold - (T_hold - T_knee) * exp(-(t - t_knee)/T_tau);
    }
}

void replay_log(
    const Vehicle& veh, 
    const std::string& input_file, 
    const std::string& output_file, 
    bool drive_from_torque,
    bool enable_launch_control,
    bool corrected_current_limiter,
    bool enable_resolver_compensator
) {
    auto& pt = veh.powertrain;
    auto& sn = veh.sensors;
    auto& ct = veh.controller;

    constexpr double step_period = 0.0001;
    constexpr double logger_period = 0.01;
    const int logger_step = std::max(1, static_cast<int>(std::round(logger_period/step_period)));
    const int controller_step = std::max(1, static_cast<int>(std::round(sn.controller_period/step_period)));
    const int resolver_step = std::max(1, static_cast<int>(std::round(pt.inverter_transmit_period/step_period)));

    rapidcsv::Document doc(input_file, rapidcsv::LabelParams(0));

    std::ofstream output(output_file);

    auto controller = PI(veh.controller.pi_kp, veh.controller.pi_ki);

    if (!output.is_open()) {
        std::cerr << "Error: Could not open file for writing.\n";
        return;
    }

    float stop_time = 6;
    int steps = std::round(stop_time/step_period);
    auto model = PlantModel(veh, step_period);

    PlantModel::State x{};
    PlantModel::Derivative dx{};

    output << "t,a_body,v_body,x_body,Fx_axle,Fz_Axle,kappa,RPM_true,RPM_log,T_motor,P_electrical\n";
    
    float torque_controller = std::numeric_limits<float>::infinity();
    
    float omega_motor_est = 0;
    float omega_front_est = 0;

    bool enabled_feedback = false;

    float t_enable_feedback = 0;
    float torque_inverter = 0;
    float torque_request = 0;

    for(int step = 0; step < steps; step++) {
        float t = step * step_period;
        
        float mu_scale = 1.0f;

        if (step % logger_step == 0) { // downsample to logger frequency
            float a = dx.vehicle_body.v_body;
            float v = x.vehicle_body.v_body;
            float kappa = model.tire_relaxation.kappa(veh, x.tire_relaxation);
            float rpm_true = x.rear_axle.omega_motor * 60/(2*std::numbers::pi);
            float rpm_log = model.inverter_processing.resolver_speed(x.inverter_processing, step)*60/(2*std::numbers::pi);
            float T_motor = model.inverter_processing.motor_torque(x.inverter_processing);

            float Fz_down = model.aero_effects.Fz_down(veh, v);
            float Fx_drag = model.aero_effects.Fx_drag(veh, v);
            float Fz = model.weight_transfer.Fz_rear_weight(veh, a, x.weight_transfer) + Fz_down * veh.aero.downforce_distribution_rear;
            float Fx = model.tire_model.Fx_axle(veh, Fz, kappa, mu_scale);

            float P_electrical = T_motor * x.rear_axle.omega_motor / pt.nominal_power_ratio;;
            
            output << t << ",";
            output << a << ",";
            output << v << ",";
            output << x.vehicle_body.x_body << ",";
            output << Fx << ",";
            output << Fz << ",";
            output << kappa << ",";
            output << rpm_true << ",";
            output << rpm_log << ",";
            output << T_motor << ",";
            output << P_electrical << "\n";
        }

        const size_t row_index = std::floor(t/logger_period);

        float omega_resolver = model.inverter_processing.resolver_speed(x.inverter_processing, step);
        if (step % resolver_step == 0) {
            omega_motor_est = model.sensor_processing.motor_resolver.omega_motor_est(veh, omega_resolver, enable_resolver_compensator);
        }

        omega_front_est = model.sensor_processing.front_encoders.omega_front_est(veh, x.vehicle_body.x_body/pt.wheel_radius, t);

        if(step % controller_step == 0) {
            if (drive_from_torque) {
                float iq = doc.GetCell<float>("Iq_Feedback (A)", row_index);
                torque_inverter = iq * veh.powertrain.motor_kt;
            } else {
                float tps = doc.GetCell<float>("Throttle_Pos (%)", row_index) / 100.0f;
                float pack_voltage = model.torque_limits.pack_voltage(veh, model.inverter_processing.motor_torque(x.inverter_processing), x.rear_axle.omega_motor);
                
                torque_request = model.torque_limits.calculate_torque(veh, tps, omega_resolver, pack_voltage, corrected_current_limiter); 
                
                float omega_rear = x.rear_axle.omega_rear;
                float v_front = x.vehicle_body.v_body;

                if (enable_launch_control) {
                    float v_rear_est = omega_motor_est / pt.gear_ratio * pt.wheel_radius;
                    float v_front_est = omega_front_est * pt.wheel_radius;

                    if (!enabled_feedback && v_front_est > ct.pi_enable_speed) {
                        enabled_feedback = true;
                        t_enable_feedback = t;
                    }

                    if (enabled_feedback) {
                        float feedback_fade = std::clamp(ct.pi_fade_slope * (t - t_enable_feedback), 0.0f, 1.0f);

                        // TODO_ME: minimum slip speed target 0.4m/s is a hack, it should be replaced with a proper
                        // handling of period measurement lag

                        torque_controller = 
                            compute_feedforward(veh, t) + 
                            feedback_fade * controller.calculate(
                                v_rear_est - v_front_est, 
                                std::max(v_front_est * veh.tires.tire_kappa_peak, 0.4f), 
                                t
                        );
                    } else {
                        torque_controller = compute_feedforward(veh, t);
                    }
                }
            }
        }

        if (!drive_from_torque) {
            torque_inverter = model.torque_inverter(veh, t, step, std::min(torque_request, torque_controller), x);
        }

        x = RK4_step([&veh, &model, &dx, torque_inverter, drive_from_torque, mu_scale](float _, const PlantModel::State& x) {
            dx = model.derivatives(veh, torque_inverter, x, drive_from_torque, mu_scale);
            return dx;
        }, x, t, step_period);
    }

}

int main(int argc, char *argv[]) {
    constexpr double STEP_SIZE = 0.0001;

    argparse::ArgumentParser program("vd-kernel");

    program.add_argument("config")
        .required()
        .help("specify the config file.");

    program.add_argument("input")
        .required()
        .help("specify the input file.");

    program.add_argument("output")
        .required()
        .help("specify the output file.");

    program.add_argument("--drive-from-torque")
        .default_value(false)
        .implicit_value(true);
    
    program.add_argument("--enable-launch-control")
        .default_value(false)
        .implicit_value(true);

    program.add_argument("--corrected-current-limiter")
        .default_value(false)
        .implicit_value(true);
    
    program.add_argument("--corrected-current-limiter")
        .default_value(false)
        .implicit_value(true);
    
    program.add_argument("--enable-resolver-compensator")
        .default_value(false)
        .implicit_value(true);
    
    try {
        program.parse_args(argc, argv);
    }
    catch (const std::exception& err) {
        std::cerr << err.what() << std::endl;
        std::cerr << program;
        return 1;
    }

    auto config_file = program.get<std::string>("config");
    auto input_file = program.get<std::string>("input");
    auto output_file = program.get<std::string>("output");
    auto drive_from_torque = program.get<bool>("--drive-from-torque");
    auto enable_launch_control = program.get<bool>("--enable-launch-control");
    auto corrected_current_limiter = program.get<bool>("--corrected-current-limiter");
    auto enable_resolver_compensator = program.get<bool>("--enable-resolver-compensator");

    auto vehicle = load_vehicle(config_file);

    std::cout << "replaying from: " << input_file << "\n";
    std::cout << "logging to: " << output_file << "\n";

    replay_log(
        vehicle,
        input_file, 
        output_file, 
        drive_from_torque, 
        enable_launch_control, 
        corrected_current_limiter,
        enable_resolver_compensator
    );

    return 0;
}