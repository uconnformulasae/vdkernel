#pragma once

class PI {
    float kp;
    float ki;

    float p_term = 0;
    float i_term = 0;

    float t_prev = 0;

    bool initialized = false;
public:
    PI(float kp, float ki);
    float calculate(float measurement, float setpoint, float limit, float t);
};