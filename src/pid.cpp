#include "pid.hpp"

PI::PI(float kp, float ki) : kp(kp), ki(ki) {

}

float PI::calculate(float measurement, float setpoint, float t) {
    if (!initialized) {
        t_prev = t;
        initialized = true;
    }

    float error = setpoint - measurement;
    float dt = t - t_prev;

    p_term = kp * error;
    i_term += ki * error * dt;

    t_prev = t;

    return p_term + i_term;
}