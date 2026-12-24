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
    bool drive_from_torque;
    bool enable_launch_control;
    bool corrected_current_limiter;
    bool enable_resolver_compensator;
};

struct InputEntry {
    float throttle_pct;
    float iq_current;
    float mu_scale;
};

struct ReplayInput {
    ReplayOptions options;
    std::vector<InputEntry> entries;
};

struct OutputEntry {
    float t;
    float a_body;
    float v_body;
    float x_body;
    float T_motor;
    float tire_kappa;
    float Fz_axle;
    float Fx_axle;
    float RPM_actual;
    float RPM_lagged;
    float P_electrical;
};

struct ReplayOutput {
    std::vector<OutputEntry> entries;
    bool dnf = false;
    float peak_kappa = 0;
    float t_75m = std::numeric_limits<float>::infinity();
};

ReplayOutput replay_log(Vehicle veh, const ReplayInput& replay_input);