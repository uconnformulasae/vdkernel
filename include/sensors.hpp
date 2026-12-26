#pragma once
#include "config.hpp"
#include "processing.hpp"

struct WheelEncoder {
    bool initialized = false;
    double t_prev = 0;
    double cnt_last = 0;
    double pos_prev = 0;
    double pos_start = 0;
    double omega_last = 0;
    const double tooth_spacing;

    static constexpr uint32_t N_BUFFER_EDGES = 8;
    static constexpr uint32_t WINDOW_US = 11000;
    std::array<uint32_t, N_BUFFER_EDGES> edge_buffer;
    uint32_t edge_count = 0;

    std::int64_t edge_index = 1;
    std::vector<double> tooth_error; // fraction of pitch, fixed per tooth

    WheelEncoder(const ConfigVehicle& veh);

    float edge_position(std::int64_t n) const;
    // NOTE: this is stateful, it must be called prior to RK4 evaluations then passed in
    float omega_front_est(const ConfigVehicle& veh, double theta_front, double t);
};

struct MotorResolver {
    float omega_motor_hat = 0;
    float omega_motor_prev = 0;
    
    bool initialized = false;

    float a;
    float af;
    float k;

    MotorResolver(const ConfigVehicle& veh);
    // NOTE: this is stateful, it must be called prior to RK4 evaluations then passed in
    float omega_motor_est(const ConfigVehicle& veh, double omega_resolver, bool enable_resolver_compensator);
};

struct SensorProcessing {
    WheelEncoder front_encoders;
    MotorResolver motor_resolver;

    SensorProcessing(const ConfigVehicle& veh);
};