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

    float kappa(const ConfigVehicle& veh, const State& x) const;
    Derivative derivatives(const ConfigVehicle& veh, float v_body, float omega_rear, const State& x) const;
};

struct TireModel {
    ConfigPacejka pacejka;

    float mu_at(const ConfigVehicle& veh, float kappa, float mu_scale) const;
    float Fx_axle(const ConfigVehicle& veh, float mu_eff, float Fz_axle) const;
};



ConfigPacejka compute_pacejka(const ConfigVehicle& veh);