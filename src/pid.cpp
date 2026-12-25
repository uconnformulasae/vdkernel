#include "pid.hpp"
#include <algorithm>

PI::PI(float kp, float ki) : kp(kp), ki(ki) {

}

float PI::calculate(float measurement, float setpoint, float limit, float t) {
    if (!initialized) {
        t_prev = t;
        initialized = true;
    }

    float error = setpoint - measurement;
    float dt = t - t_prev;

    p_term = kp * error;

    float i_candidate = i_term + ki * error * dt;
    float u_raw = p_term + i_candidate;
    bool saturated_high = (u_raw > limit) && (error > 0.0f);
    bool saturated_low = (u_raw < limit) && (error < 0.0f);
    
    if (!saturated_high && !saturated_low) {
        i_term = i_candidate;
    }

    float u_out = std::clamp(p_term + i_term, -limit, +limit);
    t_prev = t;
    
    return u_out;
}