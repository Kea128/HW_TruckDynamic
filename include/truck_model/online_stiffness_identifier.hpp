#pragma once

#include "truck_model/online_stiffness_adapter.hpp"
#include "truck_model/stiffness_identification.hpp"
#include "truck_model/tractor_prediction_error.hpp"

#include <deque>
#include <optional>
#include <string>

// Online cornering-stiffness identification of a tractor that runs either
// with a three-axle semitrailer or alone (docs/5, chapter 9). It needs no
// offline calibration: it starts from the tyre-data prior and reads
// production signals only, plus the coupling state and a total-mass estimate.
//  1. per configuration, forgetting least squares of the steady-state
//     gradients (K1; K2 only with the semitrailer) fused with the knowledge
//     at the start of the configuration (S39);
//  2. window prediction-error solves on excited stretches move the slip
//     level l (with the semitrailer PredictionErrorProblem and the lidar,
//     alone TractorPredictionErrorProblem);
//  3. rate-limited, bounded publication of C1f, C1r (and C2r) for the
//     current loads.
// On a coupling change the tractor's D1f, D1r start from their estimate at
// the end of the last stretch in the new configuration, or from the current
// one if there is none, carried to the new loads through the load
// sensitivity of the tyre model (S40). A coupled semitrailer starts from the
// prior because it may be a different one. The semitrailer mass is the
// total-mass estimate minus the tractor's nominal mass, its yaw inertia
// scales with it and its geometry is the nominal one.
namespace truck_model {

enum class VehicleConfiguration { tractorOnly, semitrailer };

// Window solves on public roads, where the bank changes along the route
// (docs/5, section 9.4); the rest as for the test track.
[[nodiscard]] inline PredictionErrorConfig defaultOnlinePrediction() {
    PredictionErrorConfig config;
    config.disturbanceDensity = 2.0e-3;
    return config;
}

// Per-axle knowledge D_i = W_i / (g C_i) with its variance, at the axle loads
// it was estimated for. The semitrailer entries are unused for the tractor
// alone.
struct StiffnessMemoryEntry {
    bool valid{};
    AxleLoads loads{};
    Vector<3> slip{};      // [rad*s^2/m]
    Vector<3> variance{};  // [(rad*s^2/m)^2]
};

// What the identifier has learned in each configuration. Store it at
// power-down and pass it to the constructor at the next start.
struct OnlineIdentifierMemory {
    StiffnessMemoryEntry tractorOnly{};
    StiffnessMemoryEntry semitrailer{};
};

struct OnlineIdentifierConfig {
    GradientRegressionConfig gradient{defaultOnlineGradient()};
    // Floors of the start standard deviations of K1 and K2, so that the
    // regression can always move them. [rad*s^2/m]
    double understeerGradientStdFloor{0.05 * 0.017453292519943295};
    double articulationGradientStdFloor{0.05 * 0.017453292519943295};
    // Floor on the regression variance, against over-confident fits of
    // correlated records. [rad*s^2/m]
    double regressionStdFloor{0.01 * 0.017453292519943295};

    double publishPeriod{5.0};             // evaluation cadence [s]
    double minimumRelativeChange{0.01};    // publish threshold per axle
    double maximumRelativeStep{0.05};      // per publication per axle
    double maximumRelativeDeviation{0.5};  // from the start value at this load

    bool windowEnabled{true};
    double windowLength{40.0};             // [s]
    double windowPeriod{20.0};             // [s]
    double windowMinimumAccelerationStd{0.3};  // excitation gate [m/s^2]
    // Accept a window solve when it shrinks std(l) below this fraction of
    // its prior std(l).
    double windowInformationGain{0.7};
    PredictionErrorConfig prediction{defaultOnlinePrediction()};
    ScoringOptions scoring{};
    double lidarDelay{0.25};               // nominal lidar delay [s]

    // Tyre data: start values and load sensitivity (B1)-(B5), (S40).
    StiffnessPriorConfig prior{};
    // Total-mass estimates whose axle loads differ from the applied ones by
    // less than this are not applied. [-]
    double loadChangeThreshold{0.05};
    // Relative standard deviation added to each D_i by a payload change
    // and, for the tractor's D1f and D1r, by a coupling change. [-]
    double loadChangeRelativeStd{0.05};
    double configurationChangeRelativeStd{0.10};
    // Start a coupled semitrailer from the estimate of the previous coupling
    // instead of the prior; only when it is known to be the same one.
    bool rememberSemitrailer{false};
    // Clamp of (total mass - m1). [kg]
    double minimumSemitrailerMass{2000.0};
    double maximumSemitrailerMass{50000.0};

    [[nodiscard]] std::string validationError() const;
};

struct OnlineIdentifierUpdate {
    double time{};
    VehicleConfiguration configuration{};
    // semitrailer is zero for the tractor alone.
    CorneringStiffness stiffness{};
    // articulationGradient is zero for the tractor alone.
    StiffnessCoordinates coordinates{};
    bool steadyStateUsed{};
    bool windowUsed{};
    // First publication after the start, a coupling or a payload change.
    bool restarted{};
};

struct OnlineIdentifierStatus {
    VehicleConfiguration configuration{};
    double semitrailerMass{};             // applied m2 [kg]
    StiffnessCoordinates coordinates{};   // published
    CorneringStiffness stiffness{};       // published
    GradientEstimate gradients{};
    double slipLevelVariance{};
    std::size_t publications{};
    std::size_t windowSolves{};
    std::size_t windowAccepted{};
    std::size_t configurationChanges{};
    std::size_t payloadChanges{};
    double lastEvaluationTime{};
};

class OnlineStiffnessIdentifier {
public:
    // `vehicle`: tractor data and the nominal semitrailer (mass, inertia,
    // geometry, group radius), used until a mass estimate arrives. Its
    // cornering stiffnesses are ignored. Without a valid `memory` entry for
    // `configuration` it starts from the tyre-data prior.
    OnlineStiffnessIdentifier(
        const Parameters& vehicle,
        VehicleConfiguration configuration,
        OnlineIdentifierConfig config = {},
        const OnlineIdentifierMemory& memory = {});

    // Coupling state from the vehicle. A change carries D1f and D1r to the
    // new loads, starts a coupled semitrailer from the prior with the nominal
    // mass, and restarts the regression and the windows.
    void setConfiguration(VehicleConfiguration configuration);
    // Total-mass estimate of the current configuration [kg]. With the
    // semitrailer it sets m2 = totalMass - m1 (clamped) when an axle load
    // moves by at least loadChangeThreshold; alone it is ignored. Feed only
    // estimates made after the last coupling change. Throws
    // std::invalid_argument unless finite and > 0.
    void setTotalMass(double totalMass);

    void addSample(const LateralSample& sample);
    // Ignored while the tractor runs alone.
    void addLidar(const LidarPacket& packet);

    // Returns an update when the published stiffness changed.
    std::optional<OnlineIdentifierUpdate> poll(double time);

    [[nodiscard]] const OnlineIdentifierStatus& status() const noexcept;
    // Current vehicle with the published stiffness; for the tractor alone
    // m2, iz2 and c2r are zero.
    [[nodiscard]] Parameters parameters() const;
    // Learned knowledge, the current configuration's entry being the latest
    // fused estimate.
    [[nodiscard]] OnlineIdentifierMemory memory() const;

private:
    [[nodiscard]] bool coupled() const noexcept;
    [[nodiscard]] AxleLoads loadsOf(const Parameters& vehicle) const;
    [[nodiscard]] Parameters withSemitrailerMass(double totalMass) const;
    [[nodiscard]] bool admissible(const StiffnessCoordinates& coordinates) const;
    [[nodiscard]] CorneringStiffness stiffnessAt(const StiffnessCoordinates& coordinates) const;
    [[nodiscard]] StiffnessCoordinates coordinatesOf(const CorneringStiffness& stiffness) const;
    void updateWheelbases(const CorneringStiffness& stiffness);
    void start(const StiffnessCoordinates& coordinates, const Vector<3>& variance);
    // Start values of the current configuration from `source` carried to the
    // current loads (S40); the semitrailer from the prior unless it may be
    // remembered and `source` has it.
    void startFrom(const StiffnessMemoryEntry& source, bool sourceHasSemitrailer);
    [[nodiscard]] StiffnessMemoryEntry current() const;
    [[nodiscard]] StiffnessMemoryEntry& entry(VehicleConfiguration configuration);
    [[nodiscard]] bool tryWindow(double time, StiffnessCoordinates& candidate,
                                 Vector<3>& variance);

    OnlineIdentifierConfig config_{};
    OnlineIdentifierMemory memory_{};
    Parameters nominal_{};
    Parameters vehicle_{};
    AxleLoads loads_{};
    VehicleConfiguration configuration_{};
    StiffnessCoordinates anchor_{};
    Vector<3> anchorVariance_{};
    // Latest fused estimate before the publication limits; carried over a
    // coupling change.
    StiffnessCoordinates fused_{};
    Vector<3> fusedVariance_{};
    SteadyStateGradientEstimator regression_{};
    std::deque<LateralSample> samples_;
    std::deque<LidarPacket> lidar_;
    OnlineIdentifierStatus status_{};
    double lastWindowTime_{-1.0e300};
    bool restart_{true};
};

}  // namespace truck_model
