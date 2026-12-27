#include "sim.hpp"
#include "plant.hpp"
#include "pid.hpp"
#include "rapidcsv/rapidcsv.hpp"
#include <format>
#include <initializer_list>
#include <numbers>

//#include <nanobind/nanobind.h>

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

float compute_feedforward(const ConfigVehicle& veh, double t) {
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

// Assumes replay input vector is sampled at 100Hz
ReplayOutput replay_log(
    ConfigVehicle veh, 
    const ReplayInput& replay_input
) {
    recompute_derived(veh);
    verify_config(veh);
    
    auto& pt = veh.powertrain;
    auto& sn = veh.sensors;
    auto& ct = veh.controller;

    constexpr double logger_period = 0.01;
    const double h = replay_input.options.step_time;

    std::initializer_list<float> periods = {
        logger_period,
        pt.inverter_transmit_period,
        pt.inverter_receive_period,
        sn.controller_period
    };

    for(auto period : periods) {
        const double n = std::round(period / h);
        if (!(h > 0) || n < 1 || std::abs(n*h - period) > 1e-9) {
            throw std::runtime_error(std::format("{:.2f}ms must be divisible by step time", period*1000.0f));
        }
    }
    
    const double step_period = replay_input.options.step_time;
    const int logger_step = std::max(1, static_cast<int>(std::round(logger_period/step_period)));
    const int controller_step = std::max(1, static_cast<int>(std::round(sn.controller_period/step_period)));
    const int resolver_step = std::max(1, static_cast<int>(std::round(pt.inverter_transmit_period/step_period)));

    std::vector<OutputEntry> output_entries;
    
    auto controller = PI(veh.controller.pi_kp, veh.controller.pi_ki);

    float stop_time = replay_input.options.stop_time;
    int steps = std::round(stop_time/step_period);
    output_entries.reserve(static_cast<int>(stop_time/logger_period));
    auto model = PlantModel(veh, step_period);

    PlantModel::State x{};
    PlantModel::Derivative dx{};

    float torque_pi = std::numeric_limits<float>::infinity();
    float torque_ff = std::numeric_limits<float>::infinity();
    float torque_controller = std::numeric_limits<float>::infinity();

    float omega_motor_est = 0;
    float omega_front_est = 0;

    bool enabled_feedback = false;

    float t_enable_feedback = 0;
    float torque_inverter = 0;
    float torque_request = 0;

    float t_passed_staging = 0;
    float t_passed_end = 0;
    float peak_kappa = 0;

    for(int step = 0; step < steps; step++) {
        const float t = step * step_period;
        const size_t row_index = std::floor(step/logger_step);

        if (t_passed_staging == 0 && x.vehicle_body.x_body > 0.3) {
            t_passed_staging = t;
        }

        if (t_passed_end == 0 && x.vehicle_body.x_body > 75.3) {
            t_passed_end = t;
        }

        const float step_kappa = model.tire_relaxation.kappa(veh, x.tire_relaxation);

        if (step_kappa > peak_kappa) {
            peak_kappa = step_kappa;
        }
        
        if (row_index >= replay_input.entries.size() || (replay_input.options.stop_after_75m && x.vehicle_body.x_body > 78)) {
            break;
        }

        const float mu_scale = replay_input.entries.at(row_index).mu_scale;

        if (step % logger_step == 0) { // downsample to logger frequency
            const float a_body = dx.vehicle_body.v_body;
            const float v_body = x.vehicle_body.v_body;
            const float x_body = x.vehicle_body.x_body;
            const float tire_kappa = model.tire_relaxation.kappa(veh, x.tire_relaxation);
            const float RPM_actual = x.rear_axle.omega_motor * 60/(2*std::numbers::pi);
            const float RPM_lagged = model.inverter_processing.resolver_speed(x.inverter_processing, step)*60/(2*std::numbers::pi);
            const float T_motor = x.inverter_processing.actuation_torque.output;

            const float Fz_down = model.aero_effects.Fz_down(veh, v_body);
            const float Fx_drag = model.aero_effects.Fx_drag(veh, v_body);
            const float Fz_axle = model.weight_transfer.Fz_rear_weight(veh, a_body, x.weight_transfer) + Fz_down * veh.aero.downforce_distribution_rear;
            const float mu_eff = model.tire_model.mu_at(veh, tire_kappa, mu_scale);
            const float Fx_axle = model.tire_model.Fx_axle(veh, mu_eff, Fz_axle);

            const float P_electrical = T_motor * x.rear_axle.omega_motor / pt.nominal_power_ratio;;
            
            output_entries.push_back(OutputEntry{
                .t = t,
                .a_body = a_body,
                .v_body = v_body,
                .x_body = x_body,
                .T_driver = torque_request,
                .T_ff = torque_ff,
                .T_pi = torque_pi,
                .T_controller = torque_controller,
                .T_motor = T_motor,
                .tire_kappa = tire_kappa,
                .Fz_axle = Fz_axle,
                .Fx_axle = Fx_axle,
                .RPM_actual = RPM_actual,
                .RPM_lagged = RPM_lagged,
                .P_electrical = P_electrical
            });
        }

        
        const float omega_resolver = model.inverter_processing.resolver_speed(x.inverter_processing, step);
        if (step % resolver_step == 0) {
            omega_motor_est = model.sensor_processing.motor_resolver.omega_motor_est(veh, omega_resolver, replay_input.options.enable_resolver_compensator);
        }

        omega_front_est = model.sensor_processing.front_encoders.omega_front_est(veh, x.vehicle_body.x_body/pt.wheel_radius, t);

        if(step % controller_step == 0) {
            if (replay_input.options.drive_from_torque) {
                const float iq = replay_input.entries.at(row_index).iq_current;
                torque_inverter = iq * veh.powertrain.motor_kt;
            } else {
                const float tps = replay_input.entries.at(row_index).throttle_pct / 100.0f;
                const float pack_voltage = model.torque_limits.pack_voltage(veh, x.inverter_processing.actuation_torque.output, x.rear_axle.omega_motor);
                
                torque_request = model.torque_limits.calculate_torque(veh, tps, omega_resolver, pack_voltage, replay_input.options.corrected_current_limiter); 
                
                const float omega_rear = x.rear_axle.omega_rear;
                const float v_front = x.vehicle_body.v_body;

                if (replay_input.options.enable_launch_control) {
                    const float v_rear_est = omega_motor_est / pt.gear_ratio * pt.wheel_radius;
                    const float v_front_est = omega_front_est * pt.wheel_radius;

                    if (!enabled_feedback && v_front_est > ct.pi_enable_speed) {
                        enabled_feedback = true;
                        t_enable_feedback = t;
                    }

                    if (enabled_feedback) {
                        const float feedback_fade = std::clamp(ct.pi_fade_slope * (t - t_enable_feedback), 0.0f, 1.0f);
                        
                        const float ff_term = compute_feedforward(veh, t);
                        
                        // calculate the feedback headroom as max torque req minus feedforward
                        const float cl_limit = std::max(torque_request - ff_term, 0.0f);

                        // NOTE: min slip speed is technically a hack
                        // should probably be replaced with a more principled solution?
                        torque_ff = compute_feedforward(veh, t);
                        torque_pi = feedback_fade * controller.calculate(
                            v_rear_est - v_front_est, 
                            std::max(v_front_est * ct.pi_kappa_target, ct.pi_minimum_slip_speed), 
                            cl_limit,
                            t
                        );
                        torque_controller = torque_ff + torque_pi; 
                    } else {
                        torque_controller = compute_feedforward(veh, t);
                    }
                }
            }
        }

        if (!replay_input.options.drive_from_torque) {
            torque_inverter = model.torque_inverter(veh, t, step, std::min(torque_request, torque_controller), x);
        }

        x = RK4_step([&](float _, const PlantModel::State& x) {
            dx = model.derivatives(veh, torque_inverter, x, replay_input.options.drive_from_torque, mu_scale);
            return dx;
        }, x, t, step_period);
    }

    if (x.vehicle_body.x_body >= 75.3) {
        return ReplayOutput{
            .entries = output_entries,
            .dnf = false,
            .peak_kappa = peak_kappa,
            .t_75m = t_passed_end - t_passed_staging
        };
    } else {
        return ReplayOutput{
            .entries = output_entries,
            .dnf = false,
            .peak_kappa = peak_kappa,
            .t_75m = std::numeric_limits<float>::infinity()
        };
    }

}

std::vector<InputEntry> load_log(const std::string& path) {
    rapidcsv::Document doc(path);

    const size_t throttle_pct_idx = doc.GetColumnIdx("Throttle_Pos (%)");
    const size_t iq_current_idx = doc.GetColumnIdx("Iq_Feedback (A)");
    const size_t log_row_count = doc.GetRowCount();
    std::vector<InputEntry> entries(log_row_count);

    for (size_t i = 0; i < log_row_count; i++) {
        entries[i] = InputEntry{
            .throttle_pct = doc.GetCell<float>(throttle_pct_idx, i),
            .iq_current = doc.GetCell<float>(iq_current_idx, i),
            .mu_scale = 1
        };
    }

    return entries;
}