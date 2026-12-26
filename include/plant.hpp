#pragma once
#include "inverter.hpp"
#include "sensors.hpp"
#include "tires.hpp"
#include "dynamics.hpp"

struct PlantModel {
    // algebraic
    TorqueLimits torque_limits{};
    AeroEffects aero_effects{};
    TireModel tire_model;
    SensorProcessing sensor_processing;

    // differential
    TireRelaxation tire_relaxation{};
    RearAxle rear_axle{};
    VehicleBody vehicle_body{};
    InverterProcessing inverter_processing;
    WeightTransfer weight_transfer;
    
    PlantModel(const ConfigVehicle& veh, double step_size);

    // RK4 integrates this as one flat vector, see flatten/unflatten in flat.hpp
    template <Kind K>
    struct Vars {
        InverterProcessing::Vars<K> inverter_processing;
        WeightTransfer::Vars<K> weight_transfer;
        TireRelaxation::Vars<K> tire_relaxation;
        RearAxle::Vars<K> rear_axle;
        VehicleBody::Vars<K> vehicle_body;
    };

    using State = Vars<Kind::State>;
    using Derivative = Vars<Kind::Derivative>;
    static_assert(flat_size<State> > 0);

    Derivative derivatives(
        const ConfigVehicle& veh, 
        float torque_inverter, 
        const State& x, 
        bool drive_from_torque,
        float mu_scale
    ) const;
    
    float torque_inverter(const ConfigVehicle& veh, float t, int step, float torque_request, const State& x);
};