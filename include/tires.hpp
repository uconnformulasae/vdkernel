#pragma once
#include <cassert>
#include "config.hpp"
#include "flat.hpp"

struct TireRelaxation {
    template <Kind K>
    struct Vars {
        float longitudinal_deflection;
    };

    using State = Vars<Kind::State>;
    using Derivative = Vars<Kind::Derivative>;
    static_assert(flat_size<State> > 0);

    float kappa(const Vehicle& veh, const State& x) const;
    Derivative derivatives(const Vehicle& veh, float v_body, float omega_rear, const State& x) const;
};

struct TireModel {
    Pacejka pacejka;

    float mu_at(const Vehicle& veh, float kappa, float mu_scale) const;
    float Fx_axle(const Vehicle& veh, float mu_eff, float Fz_axle) const;
};



Pacejka compute_pacejka(const Vehicle& veh);