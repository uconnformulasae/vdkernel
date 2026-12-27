#include "bindings.hpp"
#include "config.hpp"
#include "nanobind/nanobind.h"
#include "nanobind/stl/string.h"
#include "nanobind/stl/vector.h"
#include "nanobind/stl/array.h"
#include "nanobind/stl/optional.h"
#include "sim.hpp"

namespace nb = nanobind;

template <typename C, typename M> struct Field { const char *name; M C::*ptr; };
template <typename C, typename M> Field(const char *, M C::*) -> Field<C, M>;

template <typename T, typename... C, typename... M>
void def_pod(nb::class_<T>& cls, Field<C, M>... f) {
    (cls.def_rw(f.name, f.ptr), ...);
    cls.def("__init__", [=](T *self, M... args) {
        new (self) T{};
        ((self->*(f.ptr) = std::move(args)), ...);
    }, nb::arg(f.name)...);
}


NB_MODULE(pyvdlib, m) {
    auto replay_options = nb::class_<ReplayOptions>(m, "ReplayOptions");
    
    def_pod(
        replay_options,
        Field{"drive_from_torque", &ReplayOptions::drive_from_torque}, 
        Field{"enable_launch_control", &ReplayOptions::enable_launch_control},
        Field{"corrected_current_limiter", &ReplayOptions::corrected_current_limiter},
        Field{"enable_resolver_compensator", &ReplayOptions::enable_resolver_compensator},
        Field{"stop_after_75m", &ReplayOptions::stop_after_75m},
        Field{"step_time", &ReplayOptions::step_time},
        Field{"stop_time", &ReplayOptions::stop_time}
    );

    auto input_entry = nb::class_<InputEntry>(m, "InputEntry");
    
    def_pod(
        input_entry,
        Field{"throttle_pct", &InputEntry::throttle_pct},
        Field{"iq_current", &InputEntry::iq_current},
        Field{"mu_scale", &InputEntry::mu_scale}
    );

    auto replay_input = nb::class_<ReplayInput>(m, "ReplayInput");
    
    def_pod(
        replay_input,
        Field{"options", &ReplayInput::options},
        Field{"entries", &ReplayInput::entries}
    );

    auto output_entry = nb::class_<OutputEntry>(m, "OutputEntry");

    def_pod(
        output_entry,
        Field{"t", &OutputEntry::t},
        Field{"a_body", &OutputEntry::a_body},
        Field{"v_body", &OutputEntry::v_body},
        Field{"T_driver", &OutputEntry::T_driver},
        Field{"T_ff", &OutputEntry::T_ff},
        Field{"T_controller", &OutputEntry::T_controller},
        Field{"T_motor", &OutputEntry::T_motor},
        Field{"tire_kappa", &OutputEntry::tire_kappa},
        Field{"Fz_axle", &OutputEntry::Fz_axle},
        Field{"Fx_axle", &OutputEntry::Fx_axle},
        Field{"RPM_actual", &OutputEntry::RPM_actual},
        Field{"RPM_lagged", &OutputEntry::RPM_lagged},
        Field{"P_electrical", &OutputEntry::P_electrical}
    );

    auto replay_output = nb::class_<ReplayOutput>(m, "ReplayOutput");
    
    def_pod(
        replay_output,
        Field{"entries", &ReplayOutput::entries},
        Field{"dnf", &ReplayOutput::dnf},
        Field{"peak_kappa", &ReplayOutput::peak_kappa},
        Field{"t_75m", &ReplayOutput::t_75m}
    );

    auto config_suspension = nb::class_<ConfigSuspension>(m, "ConfigSuspension");
    
    def_pod(
        config_suspension,
        Field{"total_mass", &ConfigSuspension::total_mass},
        Field{"cg_height", &ConfigSuspension::cg_height},
        Field{"rolling_resistance", &ConfigSuspension::rolling_resistance},
        Field{"frame_wheelbase", &ConfigSuspension::frame_wheelbase},
        Field{"weight_distribution_front", &ConfigSuspension::weight_distribution_front},
        Field{"weight_distribution_rear", &ConfigSuspension::weight_distribution_rear},
        Field{"gravity_acceleration", &ConfigSuspension::gravity_acceleration},
        Field{"weight_transfer_tau", &ConfigSuspension::weight_transfer_tau},
        Field{"weight_transfer_instant_fraction", &ConfigSuspension::weight_transfer_instant_fraction},
        Field{"weight_transfer_lagged_fraction", &ConfigSuspension::weight_transfer_lagged_fraction}
    );

    auto config_powertrain = nb::class_<ConfigPowertrain>(m, "ConfigPowertrain");
    
    def_pod(
        config_powertrain,
        Field{"gear_ratio", &ConfigPowertrain::gear_ratio},
        Field{"rotor_inertia", &ConfigPowertrain::rotor_inertia},
        Field{"wheel_inertia", &ConfigPowertrain::wheel_inertia},
        Field{"rotor_inertia_wheelside", &ConfigPowertrain::rotor_inertia_wheelside},
        Field{"wheel_radius", &ConfigPowertrain::wheel_radius},
        Field{"motor_kt", &ConfigPowertrain::motor_kt},
        Field{"motor_ld", &ConfigPowertrain::motor_ld},
        Field{"motor_lq", &ConfigPowertrain::motor_lq},
        Field{"motor_phase_resistance", &ConfigPowertrain::motor_phase_resistance},
        Field{"shaft_torque_scale", &ConfigPowertrain::shaft_torque_scale},
        Field{"driveline_drag", &ConfigPowertrain::driveline_drag},
        Field{"nominal_power_ratio", &ConfigPowertrain::nominal_power_ratio},
        Field{"gearbox_efficiency", &ConfigPowertrain::gearbox_efficiency},
        Field{"motor_torque_limit", &ConfigPowertrain::motor_torque_limit},
        Field{"motor_speed_limit", &ConfigPowertrain::motor_speed_limit},
        Field{"inverter_torque_tau", &ConfigPowertrain::inverter_torque_tau},
        Field{"inverter_request_deadtime", &ConfigPowertrain::inverter_request_deadtime},
        Field{"torque_rate_limit", &ConfigPowertrain::torque_rate_limit},
        Field{"inverter_receive_period", &ConfigPowertrain::inverter_receive_period},
        Field{"inverter_transmit_period", &ConfigPowertrain::inverter_transmit_period},
        Field{"iq_limit", &ConfigPowertrain::iq_limit},
        Field{"id_limit", &ConfigPowertrain::id_limit},
        Field{"pole_pairs", &ConfigPowertrain::pole_pairs},
        Field{"bms_disch_lim", &ConfigPowertrain::bms_disch_lim},
        Field{"voltage_utilization", &ConfigPowertrain::voltage_utilization},
        Field{"initial_battery_voltage", &ConfigPowertrain::initial_battery_voltage},
        Field{"series_resistance", &ConfigPowertrain::series_resistance},
        Field{"power_limit", &ConfigPowertrain::power_limit},
        Field{"driveline_freq_locked", &ConfigPowertrain::driveline_freq_locked},
        Field{"driveline_zeta_locked", &ConfigPowertrain::driveline_zeta_locked},
        Field{"driveline_angular_freq", &ConfigPowertrain::driveline_angular_freq},
        Field{"shaft_stiffness", &ConfigPowertrain::shaft_stiffness},
        Field{"shaft_damping", &ConfigPowertrain::shaft_damping}
    );

    auto config_tires = nb::class_<ConfigTires>(m, "ConfigTires");
    
    def_pod(
        config_tires,
        Field{"tire_mu_peak", &ConfigTires::tire_mu_peak},
        Field{"tire_kappa_peak", &ConfigTires::tire_kappa_peak},
        Field{"tire_falloff_tail", &ConfigTires::tire_falloff_tail},
        Field{"tire_load_sens", &ConfigTires::tire_load_sens},
        Field{"tire_relaxation_length", &ConfigTires::tire_relaxation_length},
        Field{"tire_nominal_Fz", &ConfigTires::tire_nominal_Fz},
        Field{"tire_curvature_coefficient", &ConfigTires::tire_curvature_coefficient}
    );

    auto config_pacejka = nb::class_<ConfigPacejka>(m, "ConfigPacejka");
    
    def_pod(
        config_pacejka,
        Field{"B", &ConfigPacejka::B},
        Field{"C", &ConfigPacejka::C},
        Field{"E", &ConfigPacejka::E}
    );

    auto config_aero = nb::class_<ConfigAero>(m, "ConfigAero");
    
    def_pod(
        config_aero,
        Field{"downforce_distribution_front", &ConfigAero::downforce_distribution_front},
        Field{"downforce_distribution_rear", &ConfigAero::downforce_distribution_rear},
        Field{"drag_coefficient", &ConfigAero::drag_coefficient},
        Field{"downforce_coefficient", &ConfigAero::downforce_coefficient},
        Field{"air_density", &ConfigAero::air_density},
        Field{"frontal_area", &ConfigAero::frontal_area}
    );

    auto config_sensors = nb::class_<ConfigSensors>(m, "ConfigSensors");
    
    def_pod(
        config_sensors,
        Field{"encoder_ppr", &ConfigSensors::encoder_ppr},
        Field{"encoder_tooth_error_stddev", &ConfigSensors::encoder_tooth_error_stddev},
        Field{"encoder_seed", &ConfigSensors::encoder_seed},
        Field{"resolver_filter_tau", &ConfigSensors::resolver_filter_tau},
        Field{"controller_period", &ConfigSensors::controller_period}
    );

    auto config_controller = nb::class_<ConfigController>(m, "ConfigController");
    
    def_pod(
        config_controller,
        Field{"pi_kp", &ConfigController::pi_kp},
        Field{"pi_ki", &ConfigController::pi_ki},
        Field{"pi_fade_slope", &ConfigController::pi_fade_slope},
        Field{"pi_enable_speed", &ConfigController::pi_enable_speed},
        Field{"pi_kappa_target", &ConfigController::pi_kappa_target},
        Field{"pi_minimum_slip_speed", &ConfigController::pi_minimum_slip_speed},
        Field{"ff_ramp_rate", &ConfigController::ff_ramp_rate},
        Field{"ff_settle_tau", &ConfigController::ff_settle_tau},
        Field{"ff_nominal_mu", &ConfigController::ff_nominal_mu},
        Field{"resolver_compensator_tau", &ConfigController::resolver_compensator_tau},
        Field{"resolver_compensator_tauf", &ConfigController::resolver_compensator_tauf}
    );

    auto config_vehicle = nb::class_<ConfigVehicle>(m, "ConfigVehicle");
    
    def_pod(
        config_vehicle,
        Field{"suspension", &ConfigVehicle::suspension},
        Field{"powertrain", &ConfigVehicle::powertrain},
        Field{"tires", &ConfigVehicle::tires},
        Field{"aero", &ConfigVehicle::aero},
        Field{"sensors", &ConfigVehicle::sensors},
        Field{"controller", &ConfigVehicle::controller}
    );

    m.def("load_vehicle", &load_vehicle, nb::arg("path"));
    m.def("load_log", &load_log, nb::arg("path"));
    m.def("replay_log", &replay_log,nb::arg("veh"), nb::arg("replay_input"));
}