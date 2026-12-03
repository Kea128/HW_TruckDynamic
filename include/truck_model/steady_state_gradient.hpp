#pragma once

#include "truck_model/articulated_vehicle.hpp"
#include "truck_model/stiffness_data.hpp"

#include <deque>
#include <functional>
#include <limits>
#include <string>
#include <vector>

// Scheme B of docs/5 (appendix B.2): steady-state gradient regression.
//   delta - L1 r1 / U         = delta0 + K1 ay      (S10)
//   phi   - (L2 - lh) r1 / U  = phi0   + K2 ay      (S11)
// fitted on quasi-steady stretches by (forgetting) least squares. Neither
// relation contains I1, I2 or the sideslip, and phi enters only where it is
// constant, so the unknown lidar delay does not matter.
namespace truck_model {

struct GradientRegressionConfig {
    // Quasi-steady gate on the trailing window [t - steadinessWindow, t].
    double steadinessWindow{1.5};                         // [s]
    double maximumYawRateSpread{0.6 * 0.017453292519943295};  // [rad/s]
    double maximumAccelerationSpread{0.3};                // [m/s^2]
    double maximumSpeedSpread{0.5};                       // [m/s]
    double minimumSpeed{8.0};                             // [m/s]
    // Linear-tyre range. [m/s^2]
    double maximumLateralAcceleration{2.2};
    // A lidar record also needs the gate to hold from articulationSettling
    // before its window (semitrailer settling) to lidarDelayJitter after the
    // nominal scan instant arrival - lidarDelay.
    double articulationSettling{1.0};  // [s]
    double lidarDelay{0.25};           // [s]
    double lidarDelayJitter{0.15};     // half range [s]
    // At most one steering record per interval; neighbouring 20 Hz records of
    // a quasi-steady stretch carry almost the same information. [s]
    double decimation{0.25};
    // Exponential forgetting time constant; infinity is batch least squares.
    double forgettingTime{std::numeric_limits<double>::infinity()};
    // Accelerometer correction ay = (a_meas - bias) / scale. (B11)
    double accelerometerScale{1.0};
    double accelerometerBias{0.0};
    // Known gyro bias subtracted from r1 before the regression. [rad/s]
    double yawRateBias{0.0};
    // A fit is valid with this much total weight and this much weight on
    // each side (|ay| above sideThreshold).
    double minimumWeight{20.0};
    double minimumSideWeight{5.0};
    double sideThreshold{0.3};  // [m/s^2]

    [[nodiscard]] std::string validationError() const;
};

// z = offset + gradient * x by weighted least squares.
struct LinearFit {
    double offset{};
    double gradient{};
    // Covariance of [offset, gradient] from the residual variance.
    Matrix<2, 2> covariance{};
    double residualStd{};
    // Sum of (forgetting) weights, i.e. effective record count.
    double weight{};
    double leftWeight{};
    double rightWeight{};
    bool valid{};
};

// One record accepted by the quasi-steady gate, for logging and plots.
struct RegressionRecord {
    enum class Kind { steering, articulation, accelerometer };
    Kind kind{};
    double time{};
    double x{};  // regressor: ay, or U r1 for the accelerometer fit
    double z{};  // left-hand side of (S10), (S11) or (B11)
};

using RegressionObserver = std::function<void(const RegressionRecord&)>;

struct GradientEstimate {
    LinearFit steering;       // offset delta0 [rad], gradient K1 [rad*s^2/m]
    LinearFit articulation;   // offset phi0 [rad], gradient K2 [rad*s^2/m]
    // a_meas = bias + scale * U r1 on quasi-steady records (B11). Only
    // meaningful on a flat track: road bank enters U r1 but not a_meas.
    LinearFit accelerometer;
};

class SteadyStateGradientEstimator {
public:
    SteadyStateGradientEstimator() = default;
    SteadyStateGradientEstimator(
        const Parameters& vehicle,
        GradientRegressionConfig config);

    // Uses the geometry of `vehicle`. With multi-axle groups the equivalent
    // wheelbases (S14) also need its stiffness as a reference estimate;
    // without positive stiffness the geometric wheelbases are used.
    void configure(const Parameters& vehicle, GradientRegressionConfig config);
    // Refreshes the equivalent wheelbases from a newer stiffness estimate
    // without touching the regression.
    void updateWheelbases(const Parameters& vehicle);
    // Sets the kinematic arms of (S10) and (S11) directly, e.g. the tractor
    // running alone; leaves the regression untouched. [m]
    void setWheelbases(double tractor, double articulationArm);
    // Clears the regression and the windows.
    void reset();
    // Starts a new contiguous recording: clears the windows and pending scans
    // but keeps the regression.
    void beginSegment();

    // Samples must come in non-decreasing time.
    void addSample(const LateralSample& sample);
    // Packets may come in any order; each is used once the samples cover its
    // window.
    void addLidar(const LidarPacket& packet);

    [[nodiscard]] GradientEstimate estimate() const;
    [[nodiscard]] const GradientRegressionConfig& config() const noexcept;

    // Called for every record that passes the gate.
    void setObserver(RegressionObserver observer);

    // Batch regression over complete segments.
    [[nodiscard]] static GradientEstimate fit(
        const Parameters& vehicle,
        const std::vector<IdentificationSegment>& segments,
        const GradientRegressionConfig& config,
        const RegressionObserver& observer = {});

private:
    struct Accumulator {
        double s00{};
        double s01{};
        double s11{};
        double b0{};
        double b1{};
        double zz{};
        double weight{};
        double left{};
        double right{};
        double lastTime{-std::numeric_limits<double>::infinity()};

        void add(double time, double x, double z, double forgettingTime,
                 double sideThreshold);
        [[nodiscard]] LinearFit solve(double minimumWeight,
                                      double minimumSideWeight) const;
    };

    [[nodiscard]] double correctedAcceleration(double measured) const;
    [[nodiscard]] bool steadyOver(double start, double end) const;
    void processPendingLidar();

    GradientRegressionConfig config_{};
    double tractorWheelbase_{};
    double articulationArm_{};  // L2 - lh
    std::deque<LateralSample> window_;
    std::vector<LidarPacket> pending_;
    double lastSteeringRecord_{-std::numeric_limits<double>::infinity()};
    Accumulator steering_{};
    Accumulator articulation_{};
    Accumulator accelerometer_{};
    RegressionObserver observer_{};
};

}  // namespace truck_model
