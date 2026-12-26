#include "tires.hpp"
#include <numbers>

float TireRelaxation::kappa(const ConfigVehicle& veh, const State& x) const {
    const float sigma = veh.tires.tire_relaxation_length;
    return x.longitudinal_deflection/sigma;
}

TireRelaxation::Derivative TireRelaxation::derivatives(const ConfigVehicle& veh, float v_body, float omega_rear, const State& x) const {
    float R = veh.powertrain.wheel_radius;
    float sigma = veh.tires.tire_relaxation_length;
    float V    = std::abs(v_body);

    return {
        .longitudinal_deflection = (R*omega_rear - v_body) - (V/sigma)*x.longitudinal_deflection
    };
}

float TireModel::mu_at(const ConfigVehicle& veh, float kappa, float mu_scale) const {
    auto& tr = veh.tires;

    float C = pacejka.C;
    float B = pacejka.B;
    float E = pacejka.E;
    
    float scaled_kappa = kappa / mu_scale;

    // unitless Magic Formula (no D parameter, which corresponds to peak mu)
    float shape = std::sin(
        C * std::atan(
            B * scaled_kappa - E * (
                B * scaled_kappa - std::atan(B * scaled_kappa)
            )
        )
    );

    return mu_scale * shape;
}

float TireModel::Fx_axle(const ConfigVehicle& veh, float mu_eff, float Fz_axle) const {
    auto& tr = veh.tires;
    // split to two tires then sum
    float Fz_tire = std::max(Fz_axle, 0.0f) / 2.0f;

    // load sensitivity based on difference between Fz from the nominal Fz
    float dFz = (Fz_tire - tr.tire_nominal_Fz) / tr.tire_nominal_Fz;
    float mu_load = std::max(tr.tire_mu_peak * (1.0f - tr.tire_load_sens * dFz), 0.0f);


    return Fz_tire * 2 * mu_load * mu_eff;
}

ConfigPacejka compute_pacejka(const ConfigVehicle& veh) {
    auto& tr = veh.tires;
    
    // only allow fractional tails
    float tail = std::clamp(tr.tire_falloff_tail, 0.001f, 0.999f);

    // only allow curvatures below 1
    float curvature = std::min(tr.tire_curvature_coefficient, 0.999f);

    // only allow fractional peaks
    float peak = std::clamp(tr.tire_kappa_peak, 0.001f, 0.999f);

    // from evaluating tail = mf(kappa) as kappa->infinity then solving for C
    float C = 2.0f - (2.0f / std::numbers::pi_v<float>) * std::asin(tail);

    // from setting mf'(kappa)=0, choosing positive root, then solving for B
    // only solvable in closed form when E=0, we use it as an initial guess for root finding
    float B_initial = std::tan(std::numbers::pi_v<float> / (2.0f * C)) / peak;
    
    float B_guess = B_initial;
    
    // Newton-Raphson iteration to find mf(kappa)=0 using mf''(kappa)
    bool found_B = false;

    for (int i = 0; i < 50; i++) {
        float scaled_kappa = B_guess*peak;

        float fb = 
            scaled_kappa*(curvature - 1) -
            curvature*std::atan(scaled_kappa) + 
            std::tan(std::numbers::pi_v<float>/(2 * C));
        
        float dfb = 
            (curvature - 1) * peak -
            (curvature * peak)/(scaled_kappa*scaled_kappa + 1);

        auto B_new = B_guess - fb / dfb;

        if (std::abs(B_guess - B_new) <= 1e-5*B_guess) {
            found_B = true;
            B_guess = B_new;
            break;
        };

        B_guess = B_new;
    }

    if (!found_B) {
        throw std::runtime_error("Newton-Raphson failed to converge finding Magic Formula B coefficient");

    }
    
    float B = B_guess;
    float E = curvature;

    return ConfigPacejka {
        B, C, E
    };
}