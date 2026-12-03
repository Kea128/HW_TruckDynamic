#pragma once

#include "truck_model/stiffness_identification.hpp"

#include <deque>
#include <optional>
#include <string>

// Online layer of docs/5 (chapter 9). Runs at the control rate on production
// signals only:
//  1. forgetting least squares of the steady-state gradients K1, K2 on gated
//     quasi-steady stretches (scheme B), fused with the offline calibration;
//  2. optionally, a window prediction-error solve (scheme D) on strongly
//     excited stretches to move the slip level l;
//  3. rate-limited, bounded publication of (C1f, C1r, C2r) for the current
//     axle loads. The caller rebuilds its (K27) and MPC matrices from it.
namespace truck_model {

// The regression of the online layer forgets with a 600 s time constant; the
// offline default (no forgetting) would never track a change.
[[nodiscard]] inline GradientRegressionConfig defaultOnlineGradient() {
    GradientRegressionConfig config;
    config.forgettingTime = 600.0;
    return config;
}

struct OnlineAdapterConfig {
    GradientRegressionConfig gradient{defaultOnlineGradient()};
    // Lower bounds of the calibration standard deviations of K1 and K2 used as
    // the prior, so that a changed payload or worn tyres can still move them.
    // [rad*s^2/m]
    double understeerGradientStdFloor{0.05 * 0.017453292519943295};
    double articulationGradientStdFloor{0.05 * 0.017453292519943295};
    // Floor on the regression variance, against over-confident fits of
    // correlated records. [rad*s^2/m]
    double regressionStdFloor{0.01 * 0.017453292519943295};

    double publishPeriod{5.0};             // evaluation cadence [s]
    double minimumRelativeChange{0.01};    // publish threshold per axle
    double maximumRelativeStep{0.05};      // per publication per axle
    double maximumRelativeDeviation{0.5};  // from the calibration at this load

    bool windowEnabled{false};
    double windowLength{40.0};             // [s]
    double windowPeriod{20.0};             // [s]
    double windowMinimumAccelerationStd{0.3};  // excitation gate [m/s^2]
    // Accept a window solve when it shrinks std(l) below this fraction of the
    // prior std(l).
    double windowInformationGain{0.7};
    PredictionErrorConfig prediction{};
    ScoringOptions scoring{};
    double lidarDelay{0.25};               // calibrated nominal delay [s]

    // Payload changes (S40): the coordinates are carried to the new axle
    // loads with the load sensitivity of this tyre model, each D_i scaled by
    // D_i,prior(new) / D_i,prior(old); then this relative standard deviation
    // is added to every D_i and the regression restarts.
    StiffnessPriorConfig loadTransferPrior{};
    double loadChangeRelativeStd{0.05};
    // Axle-load changes below this relative size keep the regression. [-]
    double loadChangeThreshold{0.02};

    [[nodiscard]] std::string validationError() const;
};

struct StiffnessUpdate {
    double time{};
    CorneringStiffness stiffness{};
    StiffnessCoordinates coordinates{};
    bool steadyStateUsed{};
    bool windowUsed{};
    bool loadChanged{};
};

struct OnlineAdapterStatus {
    StiffnessCoordinates coordinates{};    // published
    CorneringStiffness stiffness{};        // published
    GradientEstimate gradients{};
    double slipLevelVariance{};
    std::size_t publications{};
    std::size_t windowSolves{};
    std::size_t windowAccepted{};
    double lastEvaluationTime{};
};

class OnlineCorneringStiffnessAdapter {
public:
    OnlineCorneringStiffnessAdapter(
        const Parameters& vehicle,
        const StiffnessCoordinates& calibrated,
        const Matrix<3, 3>& calibratedCovariance,
        OnlineAdapterConfig config = {});

    // New payload or mass estimate. D_i = W_i / (g C_i) is nearly load
    // invariant; the remaining load sensitivity is carried over with the tyre
    // model of loadTransferPrior (S40), and C is republished for the new loads.
    void setVehicle(const Parameters& vehicle);

    void addSample(const LateralSample& sample);
    void addLidar(const LidarPacket& packet);

    // Returns an update when the published stiffness changed.
    std::optional<StiffnessUpdate> poll(double time);

    [[nodiscard]] const OnlineAdapterStatus& status() const noexcept;
    // `vehicle` with the published stiffness.
    [[nodiscard]] Parameters parameters() const;

private:
    [[nodiscard]] bool tryWindow(double time, StiffnessCoordinates& candidate,
                                 Vector<3>& variance);

    OnlineAdapterConfig config_{};
    Parameters vehicle_{};
    AxleLoads loads_{};
    StiffnessCoordinates calibrated_{};
    Vector<3> calibratedVariance_{};
    SteadyStateGradientEstimator regression_{};
    std::deque<LateralSample> samples_;
    std::deque<LidarPacket> lidar_;
    OnlineAdapterStatus status_{};
    double lastWindowTime_{-1.0e300};
    bool loadChanged_{true};
};

}  // namespace truck_model
