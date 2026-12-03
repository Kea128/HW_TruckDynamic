#pragma once

#include "truck_model/articulated_vehicle.hpp"
#include "truck_model/stiffness_model.hpp"

#include <cstddef>
#include <functional>
#include <vector>

// High-fidelity "truth" tractor-semitrailer used to validate the stiffness
// estimators (docs/5, chapter 10). It is deliberately NOT the (K27) model:
// exact planar two-body equations (docs/5, section 10.2), nonlinear load-sensitive
// tyres, tyre relaxation, lateral load transfer, steering compliance, a
// three-axle semitrailer group, semitrailer rolling resistance and road bank. Fitting
// (K27) to its output therefore tests the estimators against real model error
// instead of committing the inverse crime (docs/5, section 10.1).
namespace stiffness_study {

// Magic-Formula-shaped lateral tyre characteristic with the load-dependent
// cornering coefficient and friction of the ISO 23373:2024 heavy-vehicle tyre
// model. The parameter values are this project's own, not the standard's.
struct TruthTyre {
    double nominalLoad{36000.0};             // Fz_nom [N]
    double corneringCoefficient{6.0};        // C_tyre / Fz at Fz_nom [1/rad]
    double corneringLoadSensitivity{-0.35};  // d(kappa/kappa_nom)/d(Fz/Fz_nom)
    double peakFriction{0.85};               // mu at Fz_nom
    double frictionLoadSensitivity{-0.1};    // d(mu/mu_nom)/d(Fz/Fz_nom)
    double shapeFactor{1.3};                 // C
    double curvatureFactor{-0.5};            // E
    double relaxationLength{0.6};            // sigma [m]; <= 0 removes the lag
};

struct TruthAxle {
    // Longitudinal position relative to the unit's CG, forward positive. [m]
    double position{};
    int tyresPerSide{1};
    double trackWidth{2.0};  // [m]
    // Fraction of the axle group's static load carried by this axle.
    double loadShare{1.0};
    TruthTyre tyre{};
};

struct TruthVehicleConfig {
    // Masses, inertias and a1, b1, d1, a2, b2. Cornering stiffnesses are
    // ignored: the tyres below define them.
    truck_model::Parameters geometry{};
    TruthAxle tractorFront{};
    // Axle groups. Their load-weighted centroids must sit at -b1 and -b2 so
    // that the (K27) single-axle equivalent has the same static loads. An
    // empty semitrailer group is the tractor running alone (docs/5, section
    // 9.2): the semitrailer fields of the geometry are ignored and the
    // articulation and r2 stay zero.
    std::vector<TruthAxle> tractorRear{};
    std::vector<TruthAxle> semitrailer{};
    double tractorCgHeight{1.1};    // [m]
    double semitrailerCgHeight{1.6};  // [m]
    // Steering compliance seen from the steering-angle sensor. (B3)
    double steeringTotalTrail{0.05};   // [m]
    double steeringStiffness{8.0e4};   // [N*m/rad]; <= 0 makes it rigid
    // Semitrailer rolling-resistance coefficient: F2x = -f * m2 * g.
    double semitrailerRollingResistance{0.006};
};

// Single-drive-axle tractor with duals, three-axle semitrailer with wide-base
// singles (1.31 m spacing), tyre data deliberately different from the generic
// prior of StiffnessPriorConfig so that the estimators have work to do.
[[nodiscard]] TruthVehicleConfig defaultTruthVehicle(
    const truck_model::Parameters& geometry);

// The tractor of defaultTruthVehicle running without its semitrailer.
[[nodiscard]] TruthVehicleConfig defaultTruthTractor(
    const truck_model::Parameters& geometry);

struct TruthInputs {
    // Kinematic road-wheel angle commanded through the steering, before the
    // compliance twist. [rad]
    double steering{};
    double speed{};         // prescribed U [m/s]
    double acceleration{};  // dU/dt [m/s^2]
    // Road bank: the in-plane gravity component g*sin(bank) acts along the
    // tractor's left axis on both units. [rad]
    double bank{};
};

using TruthInputProfile = std::function<TruthInputs(double)>;

struct TruthState {
    double x{};
    double y{};
    double heading{};
    double articulation{};
    double lateralVelocity{};   // v_y1
    double tractorYawRate{};      // r1
    double semitrailerYawRate{};    // r2
    // Lagged slip angle per axle: front, tractor rear group, semitrailer group.
    std::vector<double> slip;
};

struct TruthOutputs {
    double time{};
    TruthInputs inputs{};
    TruthState state{};
    double wheelSteering{};            // after compliance [rad]
    double lateralVelocityRate{};      // dv_y1/dt
    double tractorYawAcceleration{};     // dr1/dt
    double semitrailerYawAcceleration{};   // dr2/dt
    // v_y1dot + U r1 - g sin(bank): what an accelerometer at the CG reads.
    double specificForce{};
    double semitrailerLateralVelocity{};   // v_y2 of (S41)
    double frontAxleForce{};           // F1f [N]
    double tractorRearForce{};           // sum over the group [N]
    double semitrailerForce{};             // sum over the group [N]
    double hitchLateralForce{};        // F_h,y1 of the tractor Newton equation [N]
};

class TruthVehicle {
public:
    explicit TruthVehicle(TruthVehicleConfig config);

    [[nodiscard]] const TruthVehicleConfig& config() const noexcept;
    [[nodiscard]] std::size_t axleCount() const noexcept;
    [[nodiscard]] bool tractorOnly() const noexcept;

    // Straight-line equilibrium at zero steering and zero bank.
    [[nodiscard]] TruthState initialState() const;

    // One classical RK4 step of length h starting at `time`.
    void step(
        TruthState& state,
        double time,
        double h,
        const TruthInputProfile& profile) const;

    [[nodiscard]] TruthOutputs evaluate(
        const TruthState& state,
        double time,
        const TruthInputs& inputs) const;

    // Linearization at straight running and static loads: the whole-axle
    // stiffnesses the (K27) model should see, with the front axle reduced by
    // steering compliance (B3). This is the reference the estimates are
    // scored against.
    [[nodiscard]] truck_model::CorneringStiffness linearizedStiffness() const;

    // (K27) parameters with linearizedStiffness() and speed U; for the
    // tractor alone the semitrailer fields are zero (buildTractorModel).
    [[nodiscard]] truck_model::Parameters equivalentParameters(double speed) const;

    // Steady-state lateral acceleration per unit kinematic steering of the
    // linearized vehicle, U^2 / (L1 + K1 U^2). [m/s^2/rad]
    [[nodiscard]] double lateralAccelerationGain(double speed) const;

private:
    void derivative(
        const std::vector<double>& packed,
        const TruthInputs& inputs,
        std::vector<double>& rate,
        TruthOutputs* outputs) const;
    [[nodiscard]] std::vector<double> pack(const TruthState& state) const;
    void unpack(const std::vector<double>& packed, TruthState& state) const;

    TruthVehicleConfig config_;
    truck_model::AxleLoads loads_{};
    // Static load per axle, same order as TruthState::slip.
    std::vector<double> axleLoads_;
};

}  // namespace stiffness_study
