#include "config.hpp"
#include "tomlpp/toml.hpp"
#include <cmath>
#include <numbers>

namespace {

// Reads [section].key as a float. Accepts both TOML integers and floats
// (e.g. `total_mass = 305` and `cg_height = 0.2794`).
// Missing or non-numeric keys throw, so a typo in the TOML never silently
// falls back to the compiled-in default.
void read(const toml::table& root, std::string_view section, std::string_view key, float& out) {
    const toml::node_view node = root[section][key];
    if (!node)
        throw std::runtime_error(
            "vehicle config: missing key [" +
            std::string(section) + "]." + std::string(key)
        );

    std::optional<double> v = node.value<double>();  // int -> double is allowed

    if (!v) {
        throw std::runtime_error(
            "vehicle config: [" + 
            std::string(section) + "]." + 
            std::string(key) + " is not a number"
        );
    }

    out = static_cast<float>(*v);
}

} // namespace

// Fields in config.hpp that are computed from others. Their default member
// initializers only run at construction, so they must be recomputed after
// the primary values are overwritten from the TOML.
void recompute_derived(ConfigVehicle& v)
{
    auto& s  = v.suspension;
    auto& pt = v.powertrain;
    auto& a  = v.aero;
    auto& tr = v.tires;

    s.weight_distribution_rear        = 1.0f - s.weight_distribution_front;
    s.weight_transfer_lagged_fraction = 1.0f - s.weight_transfer_instant_fraction;

    a.downforce_distribution_rear = 1.0f - a.downforce_distribution_front;

    pt.rotor_inertia_wheelside = pt.rotor_inertia * pt.gear_ratio * pt.gear_ratio;
    pt.driveline_angular_freq  = 2.0f * std::numbers::pi_v<float> * pt.driveline_freq_locked;
    pt.shaft_stiffness = pt.rotor_inertia_wheelside * pt.driveline_angular_freq * pt.driveline_angular_freq;
    pt.shaft_damping = 2.0f * pt.driveline_zeta_locked * pt.driveline_angular_freq * pt.rotor_inertia_wheelside;

    
}

void verify_config(const ConfigVehicle& veh) {
    auto& ss = veh.suspension;
    auto& pt = veh.powertrain;
    auto& tr = veh.tires;
    auto& ao = veh.aero;
    auto& sn = veh.sensors;
    auto& ct = veh.controller;

    if (ss.total_mass <= 0 || std::isnan(ss.total_mass)) {
        throw std::runtime_error(std::format("degenerate config: total mass {:.2f}kg <= 0kg", ss.total_mass));
    }

    if (ss.weight_distribution_front >= 1) {
        throw std::runtime_error(std::format("degenerate config: front weight dist {:.2f}% >= 100%", ss.weight_distribution_front*100.0f));
    }

    if (ss.weight_transfer_instant_fraction >= 1) {
        throw std::runtime_error(std::format("degenerate config: instant weight transfer portion {:.2f}% >= 100%", ss.weight_transfer_instant_fraction*100.0f));
    }

    if (ss.weight_transfer_tau <= 0) {
        throw std::runtime_error(std::format("degenerate config: lagged weight transfer tau {:.4f}s <= 0s", ss.weight_transfer_tau));
    }

    if (pt.wheel_radius <= 0 || std::isnan(pt.wheel_radius)) {
        throw std::runtime_error(std::format("degenerate config: wheel radius {:.4f}m <= 0m", pt.wheel_radius));
    }

    if (pt.gear_ratio <= 0 || std::isnan(pt.gear_ratio)) {
        throw std::runtime_error(std::format("degenerate config: wheel gear ratio {:.4f} <= 0", pt.gear_ratio));
    }

    if (pt.shaft_torque_scale > 1) {
        throw std::runtime_error(std::format("degenerate config: shaft torque scale {:.2f}% > 100%", pt.shaft_torque_scale*100.0f));
    }

    if (pt.nominal_power_ratio >= 1) {
        throw std::runtime_error(std::format("degenerate config: nominal power ratio {:.2f}% >= 100%", pt.nominal_power_ratio*100.0f));
    }

    if (pt.gearbox_efficiency > 1) {
        throw std::runtime_error(std::format("degenerate config: gearbox efficiency {:.2f}% > 100%", pt.gearbox_efficiency*100.0f));
    }

    if (pt.inverter_torque_tau <= 0) {
        throw std::runtime_error(std::format("degenerate config: inverter torque tau {:.4f}s <= 0s", pt.inverter_torque_tau));
    }

    if (pt.inverter_request_deadtime < 0) {
        throw std::runtime_error(std::format("degenerate config: inverter request deadtime {:.4f}s < 0s", pt.inverter_request_deadtime));
    }

    if (pt.inverter_receive_period <= 0) {
        throw std::runtime_error(std::format("degenerate config: inverter receive period {:.4f}s <= 0s", pt.inverter_receive_period));
    }

    if (pt.inverter_transmit_period <= 0) {
        throw std::runtime_error(std::format("degenerate config: inverter receive period {:.4f}s <= 0s", pt.inverter_transmit_period));
    }

    if (tr.tire_relaxation_length <= 0) {
        throw std::runtime_error(std::format("degenerate config: tire relaxation length {:.4f}m <= 0m", tr.tire_relaxation_length));
    }

    if (tr.tire_falloff_tail > 1) {
        throw std::runtime_error(std::format("degenerate config: tire falloff tail {:.2f}% > 100%", tr.tire_falloff_tail*100.0f));
    }

    if (tr.tire_load_sens >= 1) {
        throw std::runtime_error(std::format("degenerate config: tire load sensitivity {:.2f}% >= 100%", tr.tire_load_sens*100.0f));
    }

    if (tr.tire_curvature_coefficient > 1) {
        throw std::runtime_error(std::format("degenerate config: tire curvature coefficient {:.2f} >= 1", tr.tire_curvature_coefficient));
    }

    if (ao.downforce_distribution_front >= 1) {
        throw std::runtime_error(std::format("degenerate config: front downforce dist {:.2f}% >= 100%", ao.downforce_distribution_front*100.0f));
    }

    if (sn.resolver_filter_tau <= 0) {
        throw std::runtime_error(std::format("degenerate config: resolver filter tau {:.4f}s <= 0s", sn.resolver_filter_tau));
    }

    if (sn.controller_period <= 0) {
        throw std::runtime_error(std::format("degenerate config: controller period {:.4f}s <= 0s", sn.controller_period));
    }

    if (sn.encoder_ppr <= 0) {
        throw std::runtime_error(std::format("degenerate config: encoder ppr {} <= 0", sn.encoder_ppr));
    }

    if (sn.encoder_tooth_error_stddev > 0.1) {
        throw std::runtime_error(std::format("degenerate config: encoder tooth pitch error {:.2f}% > 10%", sn.encoder_tooth_error_stddev*100.0f));
    }

    if (ct.resolver_compensator_tau <= 0) {
        throw std::runtime_error(std::format("degenerate config: resolver compensator tau <= 0", ct.resolver_compensator_tau));
    }

    if (ct.resolver_compensator_tauf <= 0) {
        throw std::runtime_error(std::format("degenerate config: resolver compensator tau-f <= 0", ct.resolver_compensator_tauf));
    }
}

ConfigVehicle load_vehicle(const std::string& path)
{
    toml::table root;
    try {
        root = toml::parse_file(path);
    } catch (const toml::parse_error& e) {
        throw std::runtime_error(std::format("vehicle config: failed to parse '{}': {}", path, e.description()));
    }

    ConfigVehicle v{};  // starts from compiled-in defaults

    // Field names match the TOML keys exactly, so stringize them.
#define LOAD(section, group, field) read(root, section, #field, v.group.field)

    // [suspension]
    LOAD("suspension", suspension, total_mass);
    LOAD("suspension", suspension, cg_height);
    LOAD("suspension", suspension, rolling_resistance);
    LOAD("suspension", suspension, frame_wheelbase);
    LOAD("suspension", suspension, weight_distribution_front);
    LOAD("suspension", suspension, gravity_acceleration);
    LOAD("suspension", suspension, weight_transfer_tau);
    LOAD("suspension", suspension, weight_transfer_instant_fraction);

    // [powertrain]
    LOAD("powertrain", powertrain, gear_ratio);
    LOAD("powertrain", powertrain, rotor_inertia);
    LOAD("powertrain", powertrain, wheel_inertia);
    LOAD("powertrain", powertrain, wheel_radius);
    LOAD("powertrain", powertrain, motor_kt);
    LOAD("powertrain", powertrain, motor_ld);
    LOAD("powertrain", powertrain, motor_lq);
    LOAD("powertrain", powertrain, motor_phase_resistance);
    LOAD("powertrain", powertrain, shaft_torque_scale);
    LOAD("powertrain", powertrain, driveline_drag);
    LOAD("powertrain", powertrain, nominal_power_ratio);
    LOAD("powertrain", powertrain, gearbox_efficiency);
    LOAD("powertrain", powertrain, motor_torque_limit);
    LOAD("powertrain", powertrain, motor_speed_limit);
    LOAD("powertrain", powertrain, inverter_torque_tau);
    LOAD("powertrain", powertrain, inverter_request_deadtime);
    LOAD("powertrain", powertrain, torque_rate_limit);
    LOAD("powertrain", powertrain, inverter_receive_period);
    LOAD("powertrain", powertrain, inverter_transmit_period);
    LOAD("powertrain", powertrain, iq_limit);
    LOAD("powertrain", powertrain, id_limit);
    LOAD("powertrain", powertrain, pole_pairs);
    LOAD("powertrain", powertrain, bms_disch_lim);
    LOAD("powertrain", powertrain, voltage_utilization);
    LOAD("powertrain", powertrain, initial_battery_voltage);
    LOAD("powertrain", powertrain, series_resistance);
    LOAD("powertrain", powertrain, power_limit);
    LOAD("powertrain", powertrain, driveline_freq_locked);
    LOAD("powertrain", powertrain, driveline_zeta_locked);

    // [tires]
    LOAD("tires", tires, tire_mu_peak);
    LOAD("tires", tires, tire_kappa_peak);
    LOAD("tires", tires, tire_falloff_tail);
    LOAD("tires", tires, tire_load_sens);
    LOAD("tires", tires, tire_relaxation_length);
    LOAD("tires", tires, tire_nominal_Fz);
    LOAD("tires", tires, tire_curvature_coefficient);

    // [aero]
    LOAD("aero", aero, downforce_distribution_front);
    LOAD("aero", aero, drag_coefficient);
    LOAD("aero", aero, downforce_coefficient);
    LOAD("aero", aero, air_density);
    LOAD("aero", aero, frontal_area);

    // [sensors]
    LOAD("sensors", sensors, encoder_ppr);
    LOAD("sensors", sensors, encoder_tooth_error_stddev);
    LOAD("sensors", sensors, encoder_seed);
    LOAD("sensors", sensors, resolver_filter_tau);
    LOAD("sensors", sensors, controller_period);

    // [controller]
    LOAD("controller", controller, pi_kp);
    LOAD("controller", controller, pi_ki);
    LOAD("controller", controller, pi_fade_slope);
    LOAD("controller", controller, pi_enable_speed);
    LOAD("controller", controller, pi_kappa_target);
    LOAD("controller", controller, pi_minimum_slip_speed);
    LOAD("controller", controller, ff_ramp_rate);
    LOAD("controller", controller, ff_settle_tau);
    LOAD("controller", controller, ff_nominal_mu);
    LOAD("controller", controller, resolver_compensator_tau);
    LOAD("controller", controller, resolver_compensator_tauf);

    recompute_derived(v);
    verify_config(v);
    
    return v;
}