#pragma once

#include "truck_model/articulated_vehicle.hpp"

#include <string>

// Cornering-stiffness parametrization and physical prior (docs/5, chapters 3
// and 4, appendix B.1). Everything here is algebra on the (K27) parameters:
// no data, no filtering.
namespace truck_model {

// Gravity used to turn static axle loads into steady-state lateral forces. The
// value only rescales D_i = W_i / (g C_i); keep it identical wherever D is
// exchanged.
inline constexpr double kStiffnessGravity = 9.81;

// Static vertical axle loads [N]. The tractor rear axle carries its own share
// plus the kingpin share (a1 + d1) / L1; see (S6).
struct AxleLoads {
    double tractorFront{};
    double tractorRear{};
    double semitrailer{};
};

// Whole-axle cornering stiffnesses [N/rad], the C1f, C1r, C2r of (K7).
struct CorneringStiffness {
    double tractorFront{};
    double tractorRear{};
    double semitrailer{};
};

// Steady-state coordinates of the stiffness triple, all in rad*s^2/m, i.e.
// slip angle per unit lateral acceleration (S12):
//   understeerGradient   K1 = D1f - D1r
//   articulationGradient K2 = D1r - D2r
//   slipLevel            l  = D1r
// with D_i = W_i / (g C_i). Steady-state data fix K1 and K2 only; l is the
// direction that only transient data or a prior can resolve.
struct StiffnessCoordinates {
    double understeerGradient{};
    double articulationGradient{};
    double slipLevel{};
};

// Throws std::invalid_argument when masses or geometry are not physical or a
// static axle load is not strictly positive. Cornering stiffnesses in
// `parameters` are not used.
[[nodiscard]] AxleLoads staticAxleLoads(const Parameters& parameters);

// Static loads of the tractor running without a semitrailer (docs/5, section
// 9.2): m1 split by b1 / L1 and a1 / L1; semitrailer is zero. Throws
// std::invalid_argument when m1, a1 or b1 is not strictly positive.
[[nodiscard]] AxleLoads tractorOnlyAxleLoads(const Parameters& parameters);

[[nodiscard]] CorneringStiffness stiffnessOf(const Parameters& parameters);
[[nodiscard]] Parameters withStiffness(
    Parameters parameters,
    const CorneringStiffness& stiffness);

// D = [D1f, D1r, D2r] = W / (g C). [rad*s^2/m]
[[nodiscard]] Vector<3> slipPerLateralAcceleration(
    const AxleLoads& loads,
    const CorneringStiffness& stiffness);

[[nodiscard]] StiffnessCoordinates coordinatesFromStiffness(
    const AxleLoads& loads,
    const CorneringStiffness& stiffness);

// True when all three D_i implied by the coordinates are strictly positive.
[[nodiscard]] bool coordinatesAdmissible(
    const StiffnessCoordinates& coordinates);

// Inverse of coordinatesFromStiffness. Throws std::invalid_argument for
// coordinates that imply a non-positive D_i.
[[nodiscard]] CorneringStiffness stiffnessFromCoordinates(
    const AxleLoads& loads,
    const StiffnessCoordinates& coordinates);

// dC/d(K1, K2, l): rows C1f, C1r, C2r; columns K1, K2, l. (S17)
[[nodiscard]] Matrix<3, 3> stiffnessJacobian(
    const AxleLoads& loads,
    const StiffnessCoordinates& coordinates);

// Coordinates of the stiffness already stored in `parameters`.
[[nodiscard]] StiffnessCoordinates steadyStateCoordinates(
    const Parameters& parameters);

// Equivalent wheelbases of the steady-state relations (S14):
//   delta - tractor * r1 / U        = K1 ay
//   phi   - articulation * r1 / U = K2 ay
// tractor = L1 + e1 and articulation = L2 - lh + e2, where e1, e2 come from the
// yaw moments of multi-axle groups and vanish for single axles. They depend
// on the stiffness ratios, so `parameters` must carry a stiffness estimate.
struct EquivalentWheelbases {
    double tractor{};         // [m]
    double articulation{};  // [m]
};

[[nodiscard]] EquivalentWheelbases equivalentWheelbases(
    const Parameters& parameters);

// Kinematic arm of (S10) for the tractor running alone (docs/5, section 9.2):
// L1 + C1r g1^2 (1/C1f + 1/C1r) / L1, i.e. equivalentWheelbases().tractor
// without the semitrailer group. Needs positive c1f and c1r. [m]
[[nodiscard]] double tractorOnlyEquivalentWheelbase(
    const Parameters& parameters);

// Speed at which the steady-state yaw gain U / (L1eq + K1 U^2) diverges,
// sqrt(-L1eq / K1) for K1 < 0; +infinity for an understeering tractor. (S15)
[[nodiscard]] double criticalSpeed(const Parameters& parameters);

// Per-axle tyre data for the physical prior. The cornering coefficient is the
// tyre cornering stiffness divided by its vertical load; it is allowed to vary
// linearly with load (B1), the shape used by the ISO 23373:2024 heavy-vehicle
// tyre model. Defaults are generic values, to be replaced with supplier data.
struct TyreAxleSpec {
    // Tyres on the axle or axle group, all sides and all axles counted.
    int tyres{2};
    // Load at which corneringCoefficient is quoted, per tyre. [N]
    double nominalTyreLoad{36000.0};
    // C_tyre / Fz at the nominal load. [1/rad] 5.73/rad is 0.1/deg.
    double corneringCoefficient{5.7};
    // d(kappa / kappa_nom) / d(Fz / Fz_nom); negative is degressive.
    double loadSensitivity{-0.2};
};

// Steering-system compliance between steering-angle sensor and road wheels:
// the aligning moment e * F1f twists the steering by e * F1f / Ks. (B3)
struct SteeringComplianceSpec {
    // Pneumatic plus caster trail. [m]
    double totalTrail{0.05};
    // Steering stiffness referred to the road wheels. [N*m/rad]
    // A non-positive value disables the correction.
    double steeringStiffness{1.0e5};
};

struct StiffnessPriorConfig {
    TyreAxleSpec tractorFront{2, 36000.0, 5.7, -0.2};
    TyreAxleSpec tractorRear{4, 33000.0, 5.7, -0.2};
    TyreAxleSpec semitrailer{6, 44000.0, 5.7, -0.2};
    SteeringComplianceSpec steering{};
    // One-sigma relative uncertainty of each axle stiffness, applied as an
    // independent log-normal spread. [-]
    double relativeStd{0.25};

    [[nodiscard]] std::string validationError() const;
};

struct StiffnessPrior {
    AxleLoads loads{};
    CorneringStiffness stiffness{};
    StiffnessCoordinates coordinates{};
    // Covariance of (K1, K2, l), first-order propagation of the log-normal
    // spread (B5). [(rad*s^2/m)^2]
    Matrix<3, 3> coordinateCovariance{};
};

// kappa(Fz) * Fz for one tyre. [N/rad]
[[nodiscard]] double tyreCorneringStiffness(
    const TyreAxleSpec& spec,
    double tyreLoad);

// Sum over the tyres of an axle carrying `axleLoad`, shared equally. [N/rad]
[[nodiscard]] double axleCorneringStiffness(
    const TyreAxleSpec& spec,
    double axleLoad);

// C / (1 + C e / Ks): effective front-axle stiffness seen from the steering
// sensor. [N/rad]
[[nodiscard]] double compliantFrontStiffness(
    double tyreStiffness,
    const SteeringComplianceSpec& steering);

[[nodiscard]] StiffnessPrior buildStiffnessPrior(
    const Parameters& parameters,
    const StiffnessPriorConfig& config = {});

// buildStiffnessPrior of the tractor running alone: tractorOnlyAxleLoads,
// zero semitrailer stiffness, articulationGradient zero and a zero row and
// column for it in the covariance.
[[nodiscard]] StiffnessPrior buildTractorOnlyPrior(
    const Parameters& parameters,
    const StiffnessPriorConfig& config = {});

// D_i = W_i / (g C_i) of the tyre model of `config` at the given axle loads;
// a zero semitrailer load gives a zero D2r. A load change carries each
// calibrated D_i over by the ratio of these values at the new and the old
// loads (S40).
[[nodiscard]] Vector<3> priorSlipPerLateralAcceleration(
    const AxleLoads& loads,
    const StiffnessPriorConfig& config = {});

}  // namespace truck_model
