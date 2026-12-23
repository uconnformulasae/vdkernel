#pragma once
#include "config.hpp"
#include "processing.hpp"

struct WheelEncoder {
    bool initialized = false;
    double t_prev = 0;
    double cnt_last = 0;
    double pos_prev = 0;
    double pos_next_edge = 0;
    double omega_last = 0;

    // NOTE: this is stateful, it must be called prior to RK4 evaluations then passed in
    float omega_front_est(const Vehicle& veh, double theta_front, double t);
};

struct MotorResolver {
    float omega_motor_hat = 0;
    float omega_motor_prev = 0;
    
    bool initialized = false;

    float a;
    float af;
    float k;

    MotorResolver(const Vehicle& veh);
    // NOTE: this is stateful, it must be called prior to RK4 evaluations then passed in
    float omega_rear_est(const Vehicle& veh, double omega_resolver);
};

struct AngleDifferentiator {
    float omega_motor_prev = 0;

    AngleDifferentiator(const Vehicle& veh);
    
    // NOTE: this is stateful, it must be called prior to RK4 evaluations then passed in
    float omega_rear_est(const Vehicle& veh, double theta_resolver);
};

struct SensorProcessing {
    WheelEncoder front_encoders;
    MotorResolver motor_resolver;

    SensorProcessing(const Vehicle& veh);
};