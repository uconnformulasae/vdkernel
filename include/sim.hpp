#pragma once
#include <vector>
#include <cstdint>
#include <array>
#include "config.hpp"

// MODELING ASSUMPTIONS:
// diff is effectively locked under launch acceleration
// left and right rear tires have equal grip
// all wheels have equal rolling resistance
// front wheel velocity is kinematically locked to body velocity
// current loop tracks torque perfectly
// there is no significant noise/delay on the voltage reading used to calculate power limits

struct ReplayOptions {
    bool drive_from_torque = false;
    bool enable_launch_control = false;
    bool corrected_current_limiter = false;
    bool enable_resolver_compensator = false;
    bool stop_after_75m = false;
    double step_time = 0.0001;
    double stop_time = 7;
};

struct InputEntry {
    float throttle_pct = 0;
    float iq_current = 0;
    float mu_scale = 1;
};

struct ReplayInput {
    ReplayOptions options{};
    std::vector<InputEntry> entries{};
};

struct OutputEntry {
    float t = 0;
    float a_body = 0;
    float v_body = 0;
    float x_body = 0;
    float T_driver = 0;
    float T_ff = 0;
    float T_pi = 0;
    float T_controller = 0;
    float T_motor = 0;
    float tire_kappa = 0;
    float Fz_axle = 0;
    float Fx_axle = 0;
    float RPM_actual = 0;
    float RPM_lagged = 0;
    float P_electrical = 0;
};

struct ReplayOutput {
    std::vector<OutputEntry> entries{};
    bool dnf = false;
    float peak_kappa = 0;
    float t_75m = std::numeric_limits<float>::infinity();
};

ReplayOutput replay_log(ConfigVehicle veh, const ReplayInput& replay_input);
std::vector<InputEntry> load_log(const std::string& path);