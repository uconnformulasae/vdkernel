#pragma once
#include "flat.hpp"

struct RateLimiter {
    double slew_up;
    double slew_down;
    double x_prev;
    double t_prev;
    
    RateLimiter(double slew_up, double slew_down, double x_initial);

    // NOTE: this is stateful, do not call it in anything RK4's derivative evaluations evaluate
    double slew(double x, double t);
};

struct DiscreteDelay {
    std::vector<double> x_buffer;
    size_t write_idx = 0;
    size_t n_samples;

    DiscreteDelay(double t_delay, double x_initial, double dt);

    // NOTE: this is stateful, do not call it in anything RK4's derivative evaluations evaluate
    double update(double x);
};


struct ZOH {
    float x_prev;
    int step_prev;
    int steps_per_period;

    ZOH(double period, double step_size, float x_initial);

    // NOTE: this is stateful, do not call it in anything RK4's derivative evaluations evaluate
    float zoh(float x, int step);
};

struct LowpassOrder1 {
    template <Kind K>
    struct Vars {
        float output;
    };

    using State = Vars<Kind::State>;
    using Derivative = Vars<Kind::Derivative>;
    static_assert(flat_size<State> > 0);

    float tau;

    LowpassOrder1(float tau);

    Derivative derivatives(float u, const State& x) const;
};