#include "processing.hpp"

RateLimiter::RateLimiter(
    double slew_up, 
    double slew_down, 
    double x_initial
) : 
    slew_up(slew_up), 
    slew_down(slew_down), 
    x_prev(x_initial), 
    t_prev(0) {

};

double RateLimiter::slew(double x, double t) {
    const double delta_x = x - x_prev;
    const double delta_t = t - t_prev;

    if (delta_t <= 0) {
        return x_prev;
    }

    double rate = delta_x / delta_t;

    if (rate > slew_up) {
        x_prev += slew_up * delta_t;
    } else if (rate < slew_down) {
        x_prev += slew_down * delta_t;
    } else {
        x_prev = x;
    }

    t_prev = t;
    return x_prev;
}


DiscreteDelay::DiscreteDelay(double t_delay, double x_initial, double dt) {
    n_samples = static_cast<size_t>(std::round(t_delay / dt));
    x_buffer.assign(n_samples + 1, x_initial);
}

// NOTE: this is stateful, do not call it in anything RK4's derivative evaluations evaluate
double DiscreteDelay::update(double x) {
    if (n_samples == 0) {
        return x;
    }

    x_buffer[write_idx] = x;

    size_t read_idx = (write_idx + 1) % x_buffer.size();
    double output = x_buffer[read_idx];

    write_idx = read_idx;
    return output;
}


ZOH::ZOH(
    double period, 
    double step_size, 
    float x_initial
) : 
    x_prev(x_initial), 
    step_counter(0), 
    steps_per_period(std::max(1, static_cast<int>(std::round(period / step_size)))) {

}

float ZOH::zoh(float x) {
    if (step_counter >= steps_per_period) {
        x_prev = x;
        step_counter = 0;
    }

    step_counter++;
    return x_prev;
}

LowpassOrder1::LowpassOrder1(float tau) : tau(tau) {}

LowpassOrder1::Derivative LowpassOrder1::derivatives(float u, const State& x) const {
    return {
        .output = -1/tau * x.output + 1/tau * u
    };
}
