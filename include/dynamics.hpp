#pragma once
#include "config.hpp"
#include "processing.hpp"
#include "flat.hpp"

struct WeightTransfer {
    LowpassOrder1 elastic_lag;

    template <Kind K>
    struct Vars {
        LowpassOrder1::Vars<K> elastic_lag;
    };

    using State = Vars<Kind::State>;
    using Derivative = Vars<Kind::Derivative>;
    static_assert(flat_size<State> > 0);

    WeightTransfer(const ConfigVehicle& veh);
    float Fz_total_transferred(const ConfigVehicle& veh, float a_body) const;
    float Fz_transferred_elastic(const ConfigVehicle& veh, float a_body) const;
    float Fz_transferred_instant(const ConfigVehicle& veh, float a_body) const;
    float Fz_rear_weight(const ConfigVehicle& veh, float a_body, const State& x) const;
    Derivative derivatives(const ConfigVehicle& veh, float a_body, const State& x) const;
};


struct AeroEffects {
    float Fx_drag(const ConfigVehicle& veh, float v_body) const;
    float Fz_down(const ConfigVehicle& veh, float v_body) const;
};

struct RearAxle {
    template <Kind K>
    struct Vars {
        float omega_motor;
        float omega_rear;
        float theta_twist;
        float theta_motor;
        float theta_rear;
    };

    using State = Vars<Kind::State>;
    using Derivative = Vars<Kind::Derivative>;
    static_assert(flat_size<State> > 0);

    Derivative derivatives(const ConfigVehicle& veh, float T_motor, float Fx_axle, const State& x) const;
};

struct VehicleBody {
    template <Kind K>
    struct Vars {
        float v_body;
        float x_body;
    };

    using State = Vars<Kind::State>;
    using Derivative = Vars<Kind::Derivative>;
    static_assert(flat_size<State> > 0);

    float m_eff(const ConfigVehicle& veh) const;
    float a_body(const ConfigVehicle& veh, float v_body, float Fx_axle, float Fz_down, float Fx_drag) const;

    Derivative derivatives(float a_body, const State& x) const;
};