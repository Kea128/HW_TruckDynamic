// online_stiffness_identifier.hpp
//
// Online identification of the axle cornering stiffnesses of a tractor that
// runs with a semitrailer or alone (docs/5, chapter 9), built on
// cornering_stiffness_identifier.hpp. It needs no offline calibration: it
// starts from the tyre-data prior (appendix B.1) and reads production signals
// only, plus the coupling state and a total-mass estimate.
//  1. Per configuration, forgetting least squares of the steady-state
//     gradients (S38) on quasi-steady records (K_us; K_ar only with the
//     semitrailer), fused with the start values of the configuration (S39).
//  2. Window prediction-error solves on excited stretches move the slip level
//     l (section 9.4): an augmented Kalman filter on (K27) with the lidar
//     (appendix B.3), alone on (S37b), refined by Fisher scoring (B.4.1).
//  3. Rate-limited, bounded publication of C1f, C1r (and C2r) for the current
//     loads (section 9.5).
// A coupling change starts the tractor's D1f, D1r from their memory in the
// new configuration, or from the configuration just left, carried to the new
// loads (S40a); a coupled semitrailer starts from the prior. The semitrailer
// mass is the total-mass estimate minus the tractor's (S40b), and a payload
// change carries the estimate (S40). memory() and importMemory() keep what
// was learned across power cycles.
//
// A window solve takes tens of milliseconds on a desktop and much longer on
// an ECU. poll() runs it inside the call, as the reference implementation
// does. Asynchronously, takeJob(time) snapshots the solve that the evaluation
// at `time` is due to run, runJob() computes it, handBack() makes the outcome
// the window candidate of the next evaluation, and publish(time) runs the
// evaluation; poll(time) is the four in one call. An outcome handed back
// before publish(time) of its own cycle gives exactly what poll(time) gives;
// one that comes back later is used by the next evaluation, unless the
// generation changed since its job was taken (a configuration change, an
// applied mass estimate or a memory import). One control cycle:
//   identifier.setConfiguration(state);  // then setTotalMass, addSample, addLidar
//   if (auto job = identifier.takeJob(now)) { post *job to a worker; }
//   if (an outcome of runJob() is ready) { identifier.handBack(outcome); }
//   if (const auto update = identifier.publish(now)) { use update->stiffness; }
// setConfiguration() must come before addSample() and addLidar() of the same
// cycle (a change clears the regression and the window buffers), takeJob(now)
// before publish(now).
//
// Threading: an identifier belongs to one thread, the control task; none of
// its members may be called concurrently. runJob() is static and reads only
// its argument, so jobs may run on any thread, also several at once, while
// the control task goes on; pass jobs and outcomes between the threads with
// your own synchronization.
//
// C++17 standard library only, header only, no early return, no exceptions:
// invalid samples, packets, masses and memory entries are rejected and counted
// in the status; an invalid configuration or vehicle is reported by
// validationError(), and then nothing is accepted or published. The numerics
// follow the reference implementation step by step.
#pragma once

#include "cornering_stiffness_identifier.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace csi {

// ---- Configuration ----------------------------------------------------------

// Steady-state gradient regression of appendix B.2 on quasi-steady records:
//   z1 = delta_m - L1,eq (r1_m - b_r) / U = delta0 + K_us a   (B6)
//   z2 = phi_m   - Lar,eq (r1_m - b_r) / U = phi0  + K_ar a
// with a = (a_m - bias) / scale (B11). The nominal lidar delay of the
// articulation records is OnlineIdentifierConfig::lidarDelay.
struct GradientRegressionConfig {
    // Quasi-steady gate on the trailing window [t - steadinessWindow, t].
    double steadinessWindow{1.5};                             // [s]
    double maximumYawRateSpread{0.6 * 0.017453292519943295};  // [rad/s]
    double maximumAccelerationSpread{0.3};                    // [m/s^2]
    double maximumSpeedSpread{0.5};                           // [m/s]
    double minimumSpeed{8.0};                                 // [m/s]
    double maximumLateralAcceleration{2.2};                   // linear-tyre range [m/s^2]
    // An articulation record also needs the gate to hold from
    // articulationSettling before its window to lidarDelayJitter after its
    // nominal scan instant.
    double articulationSettling{1.0};  // [s]
    double lidarDelayJitter{0.15};     // half range [s]
    double decimation{0.25};           // at most one steering record per interval [s]
    double forgettingTime{std::numeric_limits<double>::infinity()};  // T_f; infinity: batch [s]
    double accelerometerScale{1.0};
    double accelerometerBias{0.0};  // [m/s^2]
    double yawRateBias{0.0};        // known gyro bias, e.g. from a standstill [rad/s]
    // A fit is valid with this much total weight and this much on each side
    // (|a| above sideThreshold).
    double minimumWeight{20.0};
    double minimumSideWeight{5.0};
    double sideThreshold{0.3};  // [m/s^2]

    // Empty when usable.
    [[nodiscard]] std::string validationError() const;
};

// The online regression forgets with T_f = 600 s (S38).
[[nodiscard]] inline GradientRegressionConfig defaultOnlineGradient() {
    GradientRegressionConfig config;
    config.forgettingTime = 600.0;
    return config;
}

// Augmented Kalman filter of the window solves (appendix B.3; alone section
// 9.4): (K27) or (S37b), the bank field g_b and the offsets
// [delta0, b_r, b_a, phi0] (alone without phi0).
struct PredictionErrorConfig {
    double yawRateNoiseStd{0.1 * 0.017453292519943295};  // [rad/s]
    double accelerationNoiseStd{0.05};                   // [m/s^2]
    double lidarNoiseStd{0.5 * 0.017453292519943295};    // [rad]
    // Spread of the true lidar delay around lidarDelay; inflates the lidar
    // variance by phiDot^2 jitter^2 (B23). [s]
    double lidarDelayJitterStd{0.0866};
    bool useAccelerometer{true};
    double accelerometerScale{1.0};  // c_a of (B26)
    double imuLeverArm{0.0};         // IMU ahead of the tractor CG [m]
    // Continuous process-noise densities (B21). They must stay at the level
    // of genuine model error (appendix B.7.4); public roads need the larger
    // bank density of defaultOnlinePrediction().
    double disturbanceDensity{1.0e-4};         // [(m/s^2)^2/s]
    double lateralVelocityDensity{1.0e-4};     // [m^2/s^3]
    double yawRateDensity{1.0e-6};             // [rad^2/s^3]
    double semitrailerYawRateDensity{1.0e-6};  // [rad^2/s^3]
    // Initial standard deviations of a window (B.3.5).
    double initialLateralVelocityStd{0.3};  // [m/s]
    double initialYawRateStd{0.02};         // [rad/s]
    double initialArticulationStd{0.05};    // [rad]
    double initialDisturbanceStd{0.3};      // [m/s^2]
    // Offsets delta0 [rad], b_r [rad/s], b_a [m/s^2], phi0 [rad].
    Vec4 initialOffsets{};
    double steeringOffsetStd{0.5 * 0.017453292519943295};
    double yawRateBiasStd{0.5 * 0.017453292519943295};
    double accelerationBiasStd{0.2};
    double lidarOffsetStd{3.0 * 0.017453292519943295};
    double minimumSpeed{3.0};  // slower records enter neither update nor cost [m/s]
    // A lidar packet is used when arrival - tau lies inside the window for
    // every tau in [delayLower, delayUpper].
    double delayLower{0.0};  // [s]
    double delayUpper{0.6};  // [s]

    // Empty when usable.
    [[nodiscard]] std::string validationError() const;
};

// Public roads, where the bank changes along the route (section 9.4).
[[nodiscard]] inline PredictionErrorConfig defaultOnlinePrediction() {
    PredictionErrorConfig config;
    config.disturbanceDensity = 2.0e-3;
    return config;
}

// Damped Fisher scoring (B31)-(B36b).
struct ScoringOptions {
    int maximumIterations{25};
    double initialDamping{1.0e-3};
    double costTolerance{1.0e-8};  // relative
    double stepTolerance{1.0e-4};  // in units of `scale`
    // Empty, or one entry per window parameter: (K_us, K_ar, l) with the
    // semitrailer, (K_us, l) alone; a vector of another size makes every
    // window solve of that configuration fail, as in the reference. An empty
    // scale is the start standard deviations; it sets the difference steps.
    std::vector<double> scale;
    std::vector<double> lower;
    std::vector<double> upper;
    double finiteDifferenceStep{1.0e-3};  // relative to scale (B31)

    // Empty when usable.
    [[nodiscard]] std::string validationError() const;
};

// Defaults of docs/5 sections 9.3-9.6.
struct OnlineIdentifierConfig {
    GradientRegressionConfig gradient{defaultOnlineGradient()};
    // Floors of the start standard deviations of K_us and K_ar, so that the
    // regression can always move them (S39). [rad s^2/m]
    double understeerGradientStdFloor{0.05 * 0.017453292519943295};
    double articulationGradientStdFloor{0.05 * 0.017453292519943295};
    // Floor on the regression standard deviation, against over-confident
    // fits of correlated records. [rad s^2/m]
    double regressionStdFloor{0.01 * 0.017453292519943295};

    double publishPeriod{5.0};             // evaluation cadence [s]
    double minimumRelativeChange{0.01};    // publish threshold per axle
    double maximumRelativeStep{0.05};      // per publication per axle
    double maximumRelativeDeviation{0.5};  // from the start value at the current loads

    bool windowEnabled{true};
    double windowLength{40.0};                 // [s]
    double windowPeriod{20.0};                 // [s]
    double windowMinimumAccelerationStd{0.3};  // excitation gate [m/s^2]
    // A window solve is accepted when it shrinks std(l) below this fraction
    // of its start value.
    double windowInformationGain{0.7};
    PredictionErrorConfig prediction{defaultOnlinePrediction()};
    ScoringOptions scoring{};
    double lidarDelay{0.25};  // nominal (mean) lidar delay [s]

    // Tyre data: start values and load sensitivity (B1)-(B5), (S40).
    StiffnessPriorConfig prior{};
    // Total-mass estimates whose axle loads differ from the applied ones by
    // less than this are not applied. [-]
    double loadChangeThreshold{0.05};
    // Relative standard deviation added to each D_i by a payload change (S40)
    // and to the tractor's D1f, D1r by a coupling change (S40a). [-]
    double loadChangeRelativeStd{0.05};
    double configurationChangeRelativeStd{0.10};
    // Start a coupled semitrailer from the estimate of the previous coupling
    // instead of the prior; only when it is known to be the same one.
    bool rememberSemitrailer{false};
    // Clamp of (total mass - m1) (S40b). [kg]
    double minimumSemitrailerMass{2000.0};
    double maximumSemitrailerMass{50000.0};

    // Empty when usable.
    [[nodiscard]] std::string validationError() const;
};

// ---- Output, memory and window jobs -------------------------------------------

// z = offset + gradient x by weighted least squares (B7), (B8).
struct LinearFit {
    double offset{};
    double gradient{};
    Mat2 covariance{};  // of [offset, gradient] from the residual variance
    double residualStd{};
    double weight{};  // sum of the forgetting weights
    double leftWeight{};
    double rightWeight{};
    bool valid{};
};

struct GradientEstimate {
    LinearFit steering;      // offset delta0 [rad], gradient K_us [rad s^2/m]
    LinearFit articulation;  // offset phi0 [rad], gradient K_ar [rad s^2/m]
    // a_m = bias + scale U r1 on the steering records (B11); meaningful on a
    // flat road only.
    LinearFit accelerometer;
};

// D_i = W_i / (g C_i) with its variance at the axle loads it was estimated
// for (section 9.6). Alone the semitrailer entries are zero.
struct StiffnessMemoryEntry {
    bool valid{};
    Vec3 loads{};     // W1f, W1r, W2r [N]
    Vec3 slip{};      // D1f, D1r, D2r [rad s^2/m]
    Vec3 variance{};  // [(rad s^2/m)^2]
};

// What was learned in each configuration: store memory() at power-down and
// pass it to the constructor or to importMemory() at the next start.
struct OnlineIdentifierMemory {
    StiffnessMemoryEntry tractorOnly{};
    StiffnessMemoryEntry semitrailer{};
};

struct OnlineIdentifierUpdate {
    double time{};  // of the evaluation [s]
    VehicleConfiguration configuration{};
    Stiffness stiffness{};  // semitrailer zero alone
    Vec3 coordinates{};     // K_us, K_ar, l (S12); K_ar zero alone
    bool steadyStateUsed{};
    bool windowUsed{};
    // First publication after the start, a coupling change, an applied mass
    // estimate or a memory import.
    bool restarted{};
};

struct OnlineIdentifierStatus {
    VehicleConfiguration configuration{};
    double semitrailerMass{};      // applied m2, zero alone [kg]
    Vec3 coordinates{};            // published
    Stiffness stiffness{};         // published
    GradientEstimate gradients{};  // of the last evaluation
    double slipLevelVariance{};
    std::size_t publications{};
    std::size_t windowSolves{};    // window jobs taken
    std::size_t windowAccepted{};  // window solutions used by an evaluation
    std::size_t configurationChanges{};
    std::size_t payloadChanges{};
    double lastEvaluationTime{};  // [s]
    // Outcomes of an older generation, or superseded before an evaluation used them.
    std::size_t discardedWindows{};
    // Increments on every configuration change, applied mass estimate and
    // memory import.
    std::uint64_t generation{};
    double windowComputeSeconds{};  // wall time of every outcome handed back [s]
    double lastWindowComputeSeconds{};
    std::size_t rejectedSamples{};        // non-finite, or not later than the previous one
    std::size_t rejectedPackets{};        // non-finite
    std::size_t rejectedMasses{};         // non-finite, <= 0, or loads / prior not computable
    std::size_t rejectedMemoryEntries{};  // marked valid but not usable
    std::size_t rejectedEvaluations{};    // publish() or poll() at a non-finite time
};

// A due window solve, self-contained: everything runJob() needs.
struct OnlineWindowJob {
    std::uint64_t generation{};
    std::uint64_t sequence{};  // 1, 2, ... in the order the jobs were taken
    VehicleConfiguration configuration{};
    double time{};      // of the evaluation that took it [s]
    Vehicle vehicle{};  // with the applied semitrailer mass
    PredictionErrorConfig prediction{};
    ScoringOptions scoring{};
    double lidarDelay{};       // [s]
    double informationGain{};  // windowInformationGain
    Vec3 start{};              // candidate (K_us, K_ar, l) after the fusion (S39)
    Vec3 variance{};           // its variances, the prior of the solve
    std::vector<Sample> samples;     // [time - windowLength, time]
    std::vector<LidarPacket> lidar;  // as received; empty alone
};

struct OnlineWindowOutcome {
    std::uint64_t generation{};
    std::uint64_t sequence{};
    VehicleConfiguration configuration{};
    // Converged, std(l) shrunk by informationGain and admissible: then the
    // window candidate of the next evaluation.
    bool accepted{};
    Vec3 coordinates{};  // solution, else the start; K_ar zero alone
    Vec3 variance{};     // posterior variances (B36b), else the start ones; alone [1] is the start
    // False when the data or the filter could not be used (the reference
    // implementation throws there).
    bool solved{};
    bool converged{};
    int iterations{};
    std::size_t evaluations{};  // of the criterion (B27)
    double computeSeconds{};    // wall time of runJob() [s]
};

// ---- Building blocks ------------------------------------------------------------

namespace detail {

// Precision-weighted fusion of two independent Gaussian estimates (S39).
inline void fuse(double& mean, double& variance, double other, double otherVariance) {
    const double weight = variance / (variance + otherVariance);
    mean += weight * (other - mean);
    variance = variance * otherVariance / (variance + otherVariance);
}

// Scheme B of appendix B.2 with forgetting (S38): quasi-steady gate, records
// (B6), weighted least squares (B7), (B8) in information form (B9).
class GradientRegression {
public:
    void configure(const GradientRegressionConfig& config, double lidarDelay) {
        config_ = config;
        lidarDelay_ = lidarDelay;
        reset();
    }
    // Kinematic arms L1,eq and Lar,eq of (S10), (S11) [m].
    void setWheelbases(double tractor, double articulationArm) {
        tractorWheelbase_ = tractor;
        articulationArm_ = articulationArm;
    }
    // Clears the fits, the window and the waiting lidar packets.
    void reset() {
        steering_ = Accumulator{};
        articulation_ = Accumulator{};
        accelerometer_ = Accumulator{};
        window_.clear();
        pending_.clear();
        lastSteeringRecord_ = -std::numeric_limits<double>::infinity();
    }
    // Times must not decrease.
    void addSample(const Sample& sample) {
        window_.push_back(sample);
        const double keep = config_.steadinessWindow + config_.articulationSettling + lidarDelay_ +
                            config_.lidarDelayJitter + 2.0;
        while (window_.front().time < sample.time - keep) {
            window_.pop_front();
        }
        if (sample.time - lastSteeringRecord_ >= config_.decimation - kTimeEpsilon &&
            steadyOver(sample.time - config_.steadinessWindow, sample.time)) {
            const double rate = sample.yawRate - config_.yawRateBias;
            const double acceleration = corrected(sample.lateralAcceleration);
            const double steeringSide = sample.steering - tractorWheelbase_ * rate / sample.speed;
            steering_.add(sample.time, acceleration, steeringSide, config_.forgettingTime,
                          config_.sideThreshold);
            accelerometer_.add(sample.time, sample.speed * rate, sample.lateralAcceleration,
                               config_.forgettingTime, config_.sideThreshold);
            lastSteeringRecord_ = sample.time;
        }
        processPendingLidar();
    }
    // Used once the samples cover its window; any order.
    void addLidar(const LidarPacket& packet) {
        pending_.push_back(packet);
        processPendingLidar();
    }
    [[nodiscard]] GradientEstimate estimate() const {
        GradientEstimate out;
        out.steering = steering_.solve(config_.minimumWeight, config_.minimumSideWeight);
        out.articulation = articulation_.solve(config_.minimumWeight, config_.minimumSideWeight);
        out.accelerometer = accelerometer_.solve(config_.minimumWeight, config_.minimumSideWeight);
        return out;
    }

private:
    static constexpr double kTimeEpsilon = 1.0e-9;  // [s]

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

        // (B9): the sums decay by exp(-dt / T_f), then the record is added.
        void add(double time, double x, double z, double forgettingTime, double sideThreshold) {
            if (std::isfinite(forgettingTime) && std::isfinite(lastTime) && time > lastTime) {
                const double decay = std::exp(-(time - lastTime) / forgettingTime);
                s00 *= decay;
                s01 *= decay;
                s11 *= decay;
                b0 *= decay;
                b1 *= decay;
                zz *= decay;
                weight *= decay;
                left *= decay;
                right *= decay;
            }
            lastTime = std::max(lastTime, time);
            s00 += 1.0;
            s01 += x;
            s11 += x * x;
            b0 += z;
            b1 += x * z;
            zz += z * z;
            weight += 1.0;
            if (x > sideThreshold) {
                left += 1.0;
            } else if (x < -sideThreshold) {
                right += 1.0;
            }
        }
        [[nodiscard]] LinearFit solve(double minimumWeight, double minimumSideWeight) const {
            LinearFit fit;
            fit.weight = weight;
            fit.leftWeight = left;
            fit.rightWeight = right;
            const double determinant = s00 * s11 - s01 * s01;
            if (s00 > 2.0 && determinant > 1.0e-12 * s00 * std::max(s11, 1.0e-300)) {
                fit.offset = (s11 * b0 - s01 * b1) / determinant;
                fit.gradient = (s00 * b1 - s01 * b0) / determinant;
                const double residual = std::max(zz - fit.offset * b0 - fit.gradient * b1, 0.0);
                const double variance = residual / (s00 - 2.0);
                fit.residualStd = std::sqrt(variance);
                fit.covariance[0][0] = variance * s11 / determinant;
                fit.covariance[0][1] = -variance * s01 / determinant;
                fit.covariance[1][0] = fit.covariance[0][1];
                fit.covariance[1][1] = variance * s00 / determinant;
                fit.valid = weight >= minimumWeight && left >= minimumSideWeight &&
                            right >= minimumSideWeight;
            }
            return fit;
        }
    };

    [[nodiscard]] double corrected(double measured) const {
        return (measured - config_.accelerometerBias) / config_.accelerometerScale;
    }

    // Every sample of [from, to] inside the gate, and their spreads small.
    [[nodiscard]] bool steadyOver(double from, double to) const {
        bool steady = !window_.empty() && !(window_.front().time > from + kTimeEpsilon) &&
                      !(window_.back().time < to - kTimeEpsilon);
        double minRate = std::numeric_limits<double>::infinity();
        double maxRate = -minRate;
        double minAcceleration = minRate;
        double maxAcceleration = -minRate;
        double minSpeed = minRate;
        double maxSpeed = -minRate;
        std::size_t count = 0;
        for (std::size_t k = 0; k < window_.size() && steady; ++k) {
            const auto& s = window_[k];
            if (!(s.time < from - kTimeEpsilon) && !(s.time > to + kTimeEpsilon)) {
                const double a = corrected(s.lateralAcceleration);
                if (s.speed < config_.minimumSpeed ||
                    std::abs(a) > config_.maximumLateralAcceleration) {
                    steady = false;
                } else {
                    minRate = std::min(minRate, s.yawRate);
                    maxRate = std::max(maxRate, s.yawRate);
                    minAcceleration = std::min(minAcceleration, a);
                    maxAcceleration = std::max(maxAcceleration, a);
                    minSpeed = std::min(minSpeed, s.speed);
                    maxSpeed = std::max(maxSpeed, s.speed);
                    ++count;
                }
            }
        }
        return steady && count >= 2 && maxRate - minRate <= config_.maximumYawRateSpread &&
               maxAcceleration - minAcceleration <= config_.maximumAccelerationSpread &&
               maxSpeed - minSpeed <= config_.maximumSpeedSpread;
    }

    // Articulation records (B6) at the nominal scan instant arrival - delay,
    // the vehicle channels interpolated there; packets whose window the
    // samples do not cover yet wait.
    void processPendingLidar() {
        if (!window_.empty()) {
            std::vector<LidarPacket> keep;
            for (const auto& packet : pending_) {
                const double scan = packet.arrivalTime - lidarDelay_;
                const double from = scan - config_.steadinessWindow - config_.articulationSettling;
                const double to = scan + config_.lidarDelayJitter;
                if (window_.back().time < to - kTimeEpsilon) {
                    keep.push_back(packet);
                } else if (!(window_.front().time > from + kTimeEpsilon) && steadyOver(from, to)) {
                    std::size_t upper = 1;
                    while (upper < window_.size() && window_[upper].time < scan) {
                        ++upper;
                    }
                    upper = std::min(upper, window_.size() - 1);
                    const auto& lo = window_[upper - 1];
                    const auto& hi = window_[upper];
                    const double span = hi.time - lo.time;
                    const double w =
                        span > 0.0 ? std::clamp((scan - lo.time) / span, 0.0, 1.0) : 0.0;
                    const double rate =
                        lo.yawRate + w * (hi.yawRate - lo.yawRate) - config_.yawRateBias;
                    const double speed = lo.speed + w * (hi.speed - lo.speed);
                    const double acceleration =
                        corrected(lo.lateralAcceleration +
                                  w * (hi.lateralAcceleration - lo.lateralAcceleration));
                    const double articulationSide =
                        packet.articulation - articulationArm_ * rate / speed;
                    articulation_.add(scan, acceleration, articulationSide, config_.forgettingTime,
                                      config_.sideThreshold);
                }
            }
            pending_ = std::move(keep);
        }
    }

    GradientRegressionConfig config_{};
    double lidarDelay_{};
    double tractorWheelbase_{};
    double articulationArm_{};
    std::deque<Sample> window_;
    std::vector<LidarPacket> pending_;
    double lastSteeringRecord_{-std::numeric_limits<double>::infinity()};
    Accumulator steering_{};
    Accumulator articulation_{};
    Accumulator accelerometer_{};
};

// (B27) of one window and, per possible measurement slot (yaw rate and
// accelerometer of every sample, then the lidar packets), the innovation and
// its variance; NaN where a slot is not used.
struct WindowEvaluation {
    bool valid{};
    // The model could not be built (non-finite stiffness, zero speed bin);
    // the reference implementation throws there.
    bool aborted{};
    double cost{std::numeric_limits<double>::infinity()};
    double sumSquares{};
    double logDeterminant{};
    std::size_t measurements{};
    std::vector<double> innovations;
    std::vector<double> variances;
};

// Exact first-order-hold step (B18)-(B20a) of P physical states in the N-state
// filter [x_p, g_b, delta0, b_r, b_a(, phi0)], process noise (B21).
template <std::size_t P, std::size_t N>
struct Discrete {
    std::array<std::array<double, N>, N> transition{};
    std::array<double, P> inputGain{};  // multiplies the input at the start of the step
    std::array<double, P> slopeGain{};  // multiplies its slope over the step
    std::array<std::array<double, N>, N> noise{};
};

// One exponential of [A e_1 B 0; 0 0 0 0; 0 0 0 1; 0 0 0 0] dt over
// [x_p, g_b, u, s]; the noise is the trapezoidal rule on [x_p, g_b].
template <std::size_t P, std::size_t N>
[[nodiscard]] Discrete<P, N> discretize(const std::array<std::array<double, P>, P>& a,
                                        const std::array<double, P>& b, double dt,
                                        const std::array<double, P + 1>& density) {
    std::array<std::array<double, P + 3>, P + 3> generator{};
    for (std::size_t i = 0; i < P; ++i) {
        for (std::size_t j = 0; j < P; ++j) {
            generator[i][j] = a[i][j] * dt;
        }
        generator[i][P + 1] = b[i] * dt;
    }
    generator[0][P] = dt;          // g_b enters vy1dot
    generator[P + 1][P + 2] = dt;  // du/dt = s
    const auto e = matrixExponential(generator);
    Discrete<P, N> out;
    for (std::size_t i = 0; i < N; ++i) {
        out.transition[i][i] = 1.0;
    }
    for (std::size_t i = 0; i < P; ++i) {
        for (std::size_t j = 0; j < P; ++j) {
            out.transition[i][j] = e[i][j];
        }
        out.transition[i][P] = e[i][P];
        out.transition[i][P + 1] = -e[i][P + 1];  // B (u - delta0)
        out.inputGain[i] = e[i][P + 1];
        out.slopeGain[i] = e[i][P + 2];
    }
    std::array<std::array<double, P + 1>, P + 1> f{};
    for (std::size_t i = 0; i < P + 1; ++i) {
        f[i][i] = 1.0;
    }
    for (std::size_t i = 0; i < P; ++i) {
        for (std::size_t j = 0; j < P + 1; ++j) {
            f[i][j] = e[i][j];
        }
    }
    for (std::size_t i = 0; i < P + 1; ++i) {
        for (std::size_t j = 0; j < P + 1; ++j) {
            double propagated = 0.0;
            for (std::size_t k = 0; k < P + 1; ++k) {
                propagated += f[i][k] * density[k] * f[j][k];
            }
            out.noise[i][j] = 0.5 * dt * (propagated + (i == j ? density[i] : 0.0));
        }
    }
    return out;
}

template <std::size_t N>
struct Filter {
    std::array<double, N> x{};
    std::array<std::array<double, N>, N> p{};

    template <std::size_t P>
    void predict(const Discrete<P, N>& d, double steering, double slope) {
        std::array<double, N> next{};
        for (std::size_t row = 0; row < N; ++row) {
            for (std::size_t column = 0; column < N; ++column) {
                next[row] += d.transition[row][column] * x[column];
            }
        }
        for (std::size_t i = 0; i < P; ++i) {
            next[i] += d.inputGain[i] * steering + d.slopeGain[i] * slope;
        }
        x = next;
        std::array<std::array<double, N>, N> fp{};
        for (std::size_t row = 0; row < N; ++row) {
            for (std::size_t k = 0; k < N; ++k) {
                for (std::size_t column = 0; column < N; ++column) {
                    fp[row][column] += d.transition[row][k] * p[k][column];
                }
            }
        }
        std::array<std::array<double, N>, N> result{};
        for (std::size_t i = 0; i < N; ++i) {
            for (std::size_t j = 0; j < N; ++j) {
                double sum = d.noise[i][j];
                for (std::size_t k = 0; k < N; ++k) {
                    sum += fp[i][k] * d.transition[j][k];
                }
                result[i][j] = sum;
            }
        }
        for (std::size_t i = 0; i < N; ++i) {
            for (std::size_t j = i + 1; j < N; ++j) {
                const double mean = 0.5 * (result[i][j] + result[j][i]);
                result[i][j] = mean;
                result[j][i] = mean;
            }
        }
        p = result;
    }

    // Scalar update y = h x + offset + v, v ~ N(0, r); false when the
    // innovation variance is not positive.
    [[nodiscard]] bool update(const std::array<double, N>& h, double offset, double y, double r,
                              double& innovation, double& variance) {
        std::array<double, N> ph{};
        for (std::size_t i = 0; i < N; ++i) {
            for (std::size_t j = 0; j < N; ++j) {
                ph[i] += p[i][j] * h[j];
            }
        }
        double s = r;
        double predicted = offset;
        for (std::size_t i = 0; i < N; ++i) {
            s += h[i] * ph[i];
            predicted += h[i] * x[i];
        }
        const bool positive = s > 0.0 && std::isfinite(s);
        if (positive) {
            innovation = y - predicted;
            variance = s;
            for (std::size_t i = 0; i < N; ++i) {
                x[i] += ph[i] * innovation / s;
            }
            for (std::size_t i = 0; i < N; ++i) {
                for (std::size_t j = 0; j < N; ++j) {
                    p[i][j] -= ph[i] * ph[j] / s;
                }
            }
        }
        return positive;
    }
};

// What the reference rejects by throwing: fewer than two samples, a
// non-finite value, speed <= 0, times not strictly increasing.
[[nodiscard]] inline bool windowDataUsable(const std::vector<Sample>& samples,
                                           const std::vector<LidarPacket>& lidar) {
    bool usable = samples.size() >= 2;
    for (std::size_t i = 0; i < samples.size() && usable; ++i) {
        const auto& s = samples[i];
        usable = std::isfinite(s.time) && std::isfinite(s.steering) && std::isfinite(s.yawRate) &&
                 std::isfinite(s.speed) && std::isfinite(s.lateralAcceleration) && s.speed > 0.0 &&
                 (i == 0 || s.time > samples[i - 1].time);
    }
    for (std::size_t i = 0; i < lidar.size() && usable; ++i) {
        usable = std::isfinite(lidar[i].arrivalTime) && std::isfinite(lidar[i].articulation);
    }
    return usable;
}

// Window of the coupled vehicle (appendix B.3): (K27) with g_b and the offsets
// as a 9-state Kalman filter, (B27) over the yaw-rate, accelerometer and
// lidar innovations, the lidar updated at its nominal scan instant.
class CoupledWindowProblem {
public:
    CoupledWindowProblem(const Vehicle& vehicle, const std::vector<Sample>& samples,
                         const std::vector<LidarPacket>& lidar, const PredictionErrorConfig& config)
        : vehicle_(vehicle), config_(config), samples_(&samples) {
        const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
        bool usable = config_.validationError().empty() && vehicle_.i1 > 0.0 && vehicle_.i2 > 0.0 &&
                      positive(vehicle_.m1) && positive(vehicle_.m2) && positive(vehicle_.a1) &&
                      positive(vehicle_.b1) && positive(vehicle_.a2) && positive(vehicle_.b2) &&
                      vehicle_.d1 >= 0.0 && std::isfinite(vehicle_.d1) &&
                      windowDataUsable(samples, lidar);
        if (usable) {
            loads_ = CorneringStiffnessIdentifier::axleLoads(vehicle_);
            usable = positive(loads_[0]) && positive(loads_[1]) && positive(loads_[2]);
        }
        if (usable) {
            const double first = samples.front().time;
            const double last = samples.back().time;
            for (const auto& packet : lidar) {
                if (packet.arrivalTime - config_.delayUpper >= first &&
                    packet.arrivalTime - config_.delayLower <= last) {
                    lidar_.push_back(packet);
                }
            }
            std::stable_sort(lidar_.begin(), lidar_.end(),
                             [](const LidarPacket& a, const LidarPacket& b) {
                                 return a.arrivalTime < b.arrivalTime;
                             });
            slots_ = 2 * samples.size() + lidar_.size();
        }
        usable_ = usable;
    }

    [[nodiscard]] bool usable() const { return usable_; }

    [[nodiscard]] WindowEvaluation evaluate(const Vec3& coordinates, double lidarDelay) const {
        using StateVector = std::array<double, 9>;
        struct SpeedModel {
            Mat4 a{};
            Vec4 b{};
            double step{-1.0};
            Discrete<4, 9> full{};
        };
        WindowEvaluation result;
        if (usable_ && coordinatesAdmissible(coordinates) && lidarDelay >= config_.delayLower &&
            lidarDelay <= config_.delayUpper) {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
            const auto nonNegative = [](double value) {
                return value >= 0.0 && std::isfinite(value);
            };
            const Stiffness stiffness = stiffnessFromCoordinates(loads_, coordinates);
            const auto& v = vehicle_;
            // The checks of the reference's (K27) builder, except the speed.
            const bool buildable =
                positive(v.m1) && positive(v.i1) && positive(v.a1) && positive(v.b1) &&
                positive(v.m2) && positive(v.i2) && positive(v.a2) && positive(v.b2) &&
                nonNegative(v.d1) && nonNegative(v.tractorRearGroupRadius) &&
                nonNegative(v.semitrailerGroupRadius) && positive(stiffness.tractorFront) &&
                positive(stiffness.tractorRear) && positive(stiffness.semitrailer);
            result.innovations.assign(slots_, nan);
            result.variances.assign(slots_, nan);
            const std::array<double, 5> density{config_.lateralVelocityDensity,
                                                config_.yawRateDensity,
                                                config_.semitrailerYawRateDensity, 0.0,
                                                config_.disturbanceDensity};
            std::map<long long, SpeedModel> cache;
            SpeedModel unbuildable{};
            bool aborted = false;
            // (K27) in 0.01 m/s bins, its step matrices cached per bin.
            const auto modelFor = [&](double speed, double step) -> SpeedModel& {
                const double scheduled = std::max(speed, config_.minimumSpeed);
                const long long key = std::llround(scheduled * 100.0);
                auto it = cache.find(key);
                SpeedModel* entry = &unbuildable;
                if (it != cache.end()) {
                    entry = &it->second;
                } else {
                    const double vx = static_cast<double>(key) / 100.0;
                    if (buildable && positive(vx)) {
                        SpeedModel built;
                        const auto model = CorneringStiffnessIdentifier::model(v, stiffness, vx);
                        built.a = model.a;
                        built.b = model.b;
                        entry = &cache.emplace(key, built).first->second;
                    } else {
                        aborted = true;
                    }
                }
                if (!aborted && step > 0.0 && std::abs(entry->step - step) > 1.0e-12) {
                    entry->full = discretize<4, 9>(entry->a, entry->b, step, density);
                    entry->step = step;
                }
                return *entry;
            };

            const double yawVariance = config_.yawRateNoiseStd * config_.yawRateNoiseStd;
            const double accelerationVariance =
                config_.accelerationNoiseStd * config_.accelerationNoiseStd;
            const double lidarVariance = config_.lidarNoiseStd * config_.lidarNoiseStd;
            const double jitterVariance = config_.lidarDelayJitterStd * config_.lidarDelayJitterStd;
            const Vec4 offsets = config_.initialOffsets;
            Mat4 offsetCovariance{};
            offsetCovariance[0][0] = config_.steeringOffsetStd * config_.steeringOffsetStd;
            offsetCovariance[1][1] = config_.yawRateBiasStd * config_.yawRateBiasStd;
            offsetCovariance[2][2] = config_.accelerationBiasStd * config_.accelerationBiasStd;
            offsetCovariance[3][3] = config_.lidarOffsetStd * config_.lidarOffsetStd;
            const auto record = [&result](std::size_t slot, double innovation, double variance) {
                result.sumSquares += innovation * innovation / variance;
                result.logDeterminant += std::log(variance);
                ++result.measurements;
                result.innovations[slot] = innovation;
                result.variances[slot] = variance;
            };

            const auto& samples = *samples_;
            const std::size_t count = samples.size();
            Filter<9> filter;
            for (std::size_t i = 0; i < 4; ++i) {
                filter.x[5 + i] = offsets[i];
                for (std::size_t j = 0; j < 4; ++j) {
                    filter.p[5 + i][5 + j] = offsetCovariance[i][j];
                }
            }
            filter.x[1] = samples.front().yawRate - offsets[1];
            filter.x[2] = filter.x[1];
            if (!lidar_.empty()) {
                filter.x[3] = lidar_.front().articulation - offsets[3];
            }
            filter.p[0][0] = config_.initialLateralVelocityStd * config_.initialLateralVelocityStd;
            filter.p[1][1] = config_.initialYawRateStd * config_.initialYawRateStd;
            filter.p[2][2] = config_.initialYawRateStd * config_.initialYawRateStd;
            filter.p[3][3] = config_.initialArticulationStd * config_.initialArticulationStd;
            filter.p[4][4] = config_.initialDisturbanceStd * config_.initialDisturbanceStd;

            // (B24)-(B26): yaw-rate and accelerometer rows of one sample.
            const auto measureSample = [&](std::size_t k, const SpeedModel& speedModel) {
                const auto& s = samples[k];
                if (s.speed >= config_.minimumSpeed) {
                    double innovation = 0.0;
                    double variance = 0.0;
                    StateVector h{};
                    h[1] = 1.0;
                    h[6] = 1.0;
                    if (filter.update(h, 0.0, s.yawRate, yawVariance, innovation, variance)) {
                        record(2 * k, innovation, variance);
                    }
                    if (config_.useAccelerometer) {
                        const double scale = config_.accelerometerScale;
                        const double arm = config_.imuLeverArm;
                        StateVector row{};
                        for (std::size_t i = 0; i < 4; ++i) {
                            row[i] = scale * (speedModel.a[0][i] + arm * speedModel.a[1][i]);
                        }
                        row[1] += scale * s.speed;
                        const double feedthrough = speedModel.b[0] + arm * speedModel.b[1];
                        row[5] = -scale * feedthrough;
                        row[7] = 1.0;
                        if (filter.update(row, scale * feedthrough * s.steering,
                                          s.lateralAcceleration, accelerationVariance, innovation,
                                          variance)) {
                            record(2 * k + 1, innovation, variance);
                        }
                    }
                }
            };

            measureSample(0, modelFor(samples.front().speed, -1.0));
            const std::size_t lidarSlot = 2 * count;
            std::size_t next = 0;
            for (std::size_t k = 0; k + 1 < count && !aborted; ++k) {
                const auto& s0 = samples[k];
                const auto& s1 = samples[k + 1];
                const double dt = s1.time - s0.time;
                const double speed = 0.5 * (s0.speed + s1.speed);
                // First-order hold of the measured steering between samples.
                const double slope = (s1.steering - s0.steering) / dt;
                const auto steeringAt = [&s0, slope](double t) {
                    return s0.steering + slope * (t - s0.time);
                };
                const SpeedModel& speedModel = modelFor(speed, dt);
                double current = s0.time;
                while (!aborted && next < lidar_.size() &&
                       !(lidar_[next].arrivalTime - lidarDelay > s1.time)) {
                    const double scan = lidar_[next].arrivalTime - lidarDelay;
                    const double gap = scan - current;
                    if (gap > 1.0e-12) {
                        filter.predict(discretize<4, 9>(speedModel.a, speedModel.b, gap, density),
                                       steeringAt(current), slope);
                        current = scan;
                    }
                    // (B22)-(B23): lidar row with the delay-jitter inflation.
                    StateVector h{};
                    h[3] = 1.0;
                    h[8] = 1.0;
                    const double rate = filter.x[1] - filter.x[2];
                    double innovation = 0.0;
                    double variance = 0.0;
                    if (speed >= config_.minimumSpeed &&
                        filter.update(h, 0.0, lidar_[next].articulation,
                                      lidarVariance + rate * rate * jitterVariance, innovation,
                                      variance)) {
                        record(lidarSlot + next, innovation, variance);
                    }
                    ++next;
                }
                const double rest = s1.time - current;
                if (std::abs(rest - dt) < 1.0e-12) {
                    filter.predict(speedModel.full, s0.steering, slope);
                } else if (rest > 1.0e-12) {
                    filter.predict(discretize<4, 9>(speedModel.a, speedModel.b, rest, density),
                                   steeringAt(current), slope);
                }
                measureSample(k + 1, speedModel);
            }
            result.aborted = aborted;
            result.cost = result.sumSquares + result.logDeterminant;
            result.valid = !aborted && result.measurements > 0 && std::isfinite(result.cost);
        }
        return result;
    }

private:
    Vehicle vehicle_{};
    Vec3 loads_{};
    PredictionErrorConfig config_{};
    const std::vector<Sample>* samples_{};
    std::vector<LidarPacket> lidar_;  // usable packets, ascending arrival
    std::size_t slots_{};
    bool usable_{};
};

// Window of the tractor alone (section 9.4): (S37b) with g_b and the steering,
// gyro and accelerometer offsets as a 6-state Kalman filter, (B27) over the
// yaw-rate and accelerometer innovations.
class TractorWindowProblem {
public:
    TractorWindowProblem(const Vehicle& vehicle, const std::vector<Sample>& samples,
                         const std::vector<LidarPacket>& lidar, const PredictionErrorConfig& config)
        : vehicle_(vehicle), config_(config), samples_(&samples) {
        const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
        usable_ = config_.validationError().empty() && positive(vehicle_.i1) &&
                  positive(vehicle_.m1) && positive(vehicle_.a1) && positive(vehicle_.b1) &&
                  windowDataUsable(samples, lidar);
        if (usable_) {
            loads_ = CorneringStiffnessIdentifier::tractorOnlyAxleLoads(vehicle_);
            slots_ = 2 * samples.size();
        }
    }

    [[nodiscard]] bool usable() const { return usable_; }

    // Uses K_us and l, i.e. D1f and D1r at the loads (S37a).
    [[nodiscard]] WindowEvaluation evaluate(const Vec3& coordinates) const {
        using StateVector = std::array<double, 6>;
        struct SpeedModel {
            Mat2 a{};
            Vec2 b{};
            double step{-1.0};
            Discrete<2, 6> full{};
        };
        WindowEvaluation result;
        const double front = coordinates[0] + coordinates[2];
        const double rear = coordinates[2];
        if (usable_ && front > 0.0 && rear > 0.0 && std::isfinite(front) && std::isfinite(rear)) {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
            Stiffness stiffness;
            stiffness.tractorFront = loads_[0] / (kStiffnessGravity * front);
            stiffness.tractorRear = loads_[1] / (kStiffnessGravity * rear);
            const auto& v = vehicle_;
            // The checks of the reference's (S37b) builder, except the speed.
            const bool buildable = positive(v.m1) && positive(v.i1) && positive(v.a1) &&
                                   positive(v.b1) && positive(stiffness.tractorFront) &&
                                   positive(stiffness.tractorRear) &&
                                   v.tractorRearGroupRadius >= 0.0 &&
                                   std::isfinite(v.tractorRearGroupRadius);
            result.innovations.assign(slots_, nan);
            result.variances.assign(slots_, nan);
            const std::array<double, 3> density{config_.lateralVelocityDensity,
                                                config_.yawRateDensity, config_.disturbanceDensity};
            std::map<long long, SpeedModel> cache;
            SpeedModel unbuildable{};
            bool aborted = false;
            const auto modelFor = [&](double speed, double step) -> SpeedModel& {
                const double scheduled = std::max(speed, config_.minimumSpeed);
                const long long key = std::llround(scheduled * 100.0);
                auto it = cache.find(key);
                SpeedModel* entry = &unbuildable;
                if (it != cache.end()) {
                    entry = &it->second;
                } else {
                    const double vx = static_cast<double>(key) / 100.0;
                    if (buildable && positive(vx)) {
                        SpeedModel built;
                        const auto model =
                            CorneringStiffnessIdentifier::tractorModel(v, stiffness, vx);
                        built.a = model.a;
                        built.b = model.b;
                        entry = &cache.emplace(key, built).first->second;
                    } else {
                        aborted = true;
                    }
                }
                if (!aborted && step > 0.0 && std::abs(entry->step - step) > 1.0e-12) {
                    entry->full = discretize<2, 6>(entry->a, entry->b, step, density);
                    entry->step = step;
                }
                return *entry;
            };

            const double yawVariance = config_.yawRateNoiseStd * config_.yawRateNoiseStd;
            const double accelerationVariance =
                config_.accelerationNoiseStd * config_.accelerationNoiseStd;
            const Vec3 offsets{config_.initialOffsets[0], config_.initialOffsets[1],
                               config_.initialOffsets[2]};
            Mat3 offsetCovariance{};
            offsetCovariance[0][0] = config_.steeringOffsetStd * config_.steeringOffsetStd;
            offsetCovariance[1][1] = config_.yawRateBiasStd * config_.yawRateBiasStd;
            offsetCovariance[2][2] = config_.accelerationBiasStd * config_.accelerationBiasStd;
            const auto record = [&result](std::size_t slot, double innovation, double variance) {
                result.sumSquares += innovation * innovation / variance;
                result.logDeterminant += std::log(variance);
                ++result.measurements;
                result.innovations[slot] = innovation;
                result.variances[slot] = variance;
            };

            const auto& samples = *samples_;
            const std::size_t count = samples.size();
            Filter<6> filter;
            for (std::size_t i = 0; i < 3; ++i) {
                filter.x[3 + i] = offsets[i];
                for (std::size_t j = 0; j < 3; ++j) {
                    filter.p[3 + i][3 + j] = offsetCovariance[i][j];
                }
            }
            filter.x[1] = samples.front().yawRate - offsets[1];
            filter.p[0][0] = config_.initialLateralVelocityStd * config_.initialLateralVelocityStd;
            filter.p[1][1] = config_.initialYawRateStd * config_.initialYawRateStd;
            filter.p[2][2] = config_.initialDisturbanceStd * config_.initialDisturbanceStd;

            const auto measureSample = [&](std::size_t k, const SpeedModel& speedModel) {
                const auto& s = samples[k];
                if (s.speed >= config_.minimumSpeed) {
                    double innovation = 0.0;
                    double variance = 0.0;
                    StateVector h{};
                    h[1] = 1.0;
                    h[4] = 1.0;
                    if (filter.update(h, 0.0, s.yawRate, yawVariance, innovation, variance)) {
                        record(2 * k, innovation, variance);
                    }
                    if (config_.useAccelerometer) {
                        const double scale = config_.accelerometerScale;
                        const double arm = config_.imuLeverArm;
                        StateVector row{};
                        for (std::size_t i = 0; i < 2; ++i) {
                            row[i] = scale * (speedModel.a[0][i] + arm * speedModel.a[1][i]);
                        }
                        row[1] += scale * s.speed;
                        const double feedthrough = speedModel.b[0] + arm * speedModel.b[1];
                        row[3] = -scale * feedthrough;
                        row[5] = 1.0;
                        if (filter.update(row, scale * feedthrough * s.steering,
                                          s.lateralAcceleration, accelerationVariance, innovation,
                                          variance)) {
                            record(2 * k + 1, innovation, variance);
                        }
                    }
                }
            };

            measureSample(0, modelFor(samples.front().speed, -1.0));
            for (std::size_t k = 0; k + 1 < count && !aborted; ++k) {
                const auto& s0 = samples[k];
                const auto& s1 = samples[k + 1];
                const double dt = s1.time - s0.time;
                const double speed = 0.5 * (s0.speed + s1.speed);
                const double slope = (s1.steering - s0.steering) / dt;
                const SpeedModel& speedModel = modelFor(speed, dt);
                filter.predict(speedModel.full, s0.steering, slope);
                measureSample(k + 1, speedModel);
            }
            result.aborted = aborted;
            result.cost = result.sumSquares + result.logDeterminant;
            result.valid = !aborted && result.measurements > 0 && std::isfinite(result.cost);
        }
        return result;
    }

private:
    Vehicle vehicle_{};
    Vec3 loads_{};
    PredictionErrorConfig config_{};
    const std::vector<Sample>* samples_{};
    std::size_t slots_{};
    bool usable_{};
};

struct ScoringResult {
    // Dimensions or options inconsistent, a start or difference point not
    // admissible, a model not buildable, the information not positive
    // definite: where the reference implementation throws.
    bool failed{};
    std::vector<double> parameters;
    std::vector<double> covariance;  // (H/2)^-1 (B36b), row-major
    double cost{};
    int iterations{};
    bool converged{};
    std::size_t evaluations{};
};

// Damped Fisher scoring on J = (B27) + (theta - m)^T W (theta - m) with
// forward-difference sensitivities of every innovation and its variance:
// gradient (B34), expected Hessian (B35), damped step (B36a), covariance
// (B36b). `function(theta)` returns a WindowEvaluation.
template <class Residuals>
[[nodiscard]] ScoringResult fisherScoring(const Residuals& function, std::vector<double> theta,
                                          const std::vector<double>& priorMean,
                                          const std::vector<double>& priorInformation,
                                          const ScoringOptions& options) {
    const std::size_t n = theta.size();
    ScoringResult result;
    const auto pick = [n](const std::vector<double>& values, double fallback) {
        return values.empty() ? std::vector<double>(n, fallback) : values;
    };
    const auto scale = pick(options.scale, 1.0);
    const auto lower = pick(options.lower, -std::numeric_limits<double>::infinity());
    const auto upper = pick(options.upper, std::numeric_limits<double>::infinity());
    bool failed = n == 0 || priorMean.size() != n || priorInformation.size() != n * n ||
                  scale.size() != n || lower.size() != n || upper.size() != n;
    for (std::size_t i = 0; i < n && !failed; ++i) {
        failed = upper[i] < lower[i];
    }
    const auto clampBox = [&](std::vector<double> value) {
        for (std::size_t i = 0; i < n; ++i) {
            value[i] = std::clamp(value[i], lower[i], upper[i]);
        }
        return value;
    };
    const auto priorTerm = [&](const std::vector<double>& t) {
        double sum = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = 0; j < n; ++j) {
                sum += (t[i] - priorMean[i]) * priorInformation[i * n + j] * (t[j] - priorMean[j]);
            }
        }
        return sum;
    };
    const auto evaluateAt = [&](const std::vector<double>& t) {
        ++result.evaluations;
        WindowEvaluation e = function(t);
        failed = failed || e.aborted;
        return e;
    };

    WindowEvaluation current;
    double cost = 0.0;
    if (!failed) {
        theta = clampBox(theta);
        current = evaluateAt(theta);
        failed = failed || !current.valid;
        cost = current.cost + priorTerm(theta);
    }
    double damping = options.initialDamping;
    std::vector<double> hessian(n * n, 0.0);
    std::vector<double> dataHessian(n * n, 0.0);
    std::vector<double> gradient(n, 0.0);

    // (B34)-(B35) from forward-difference sensitivities (inward at the upper
    // bound, the other way when a side is not admissible).
    const auto linearize = [&](const WindowEvaluation& base, const std::vector<double>& t) {
        const std::size_t slots = base.innovations.size();
        std::vector<std::vector<double>> dInnovation(n, std::vector<double>(slots, 0.0));
        std::vector<std::vector<double>> dVariance(n, std::vector<double>(slots, 0.0));
        for (std::size_t j = 0; j < n && !failed; ++j) {
            double step = options.finiteDifferenceStep * scale[j];
            auto shifted = t;
            if (shifted[j] + step > upper[j]) {
                step = -step;
            }
            shifted[j] += step;
            WindowEvaluation e = evaluateAt(shifted);
            if (!failed && !e.valid) {
                step = -step;
                shifted[j] = t[j] + step;
                e = evaluateAt(shifted);
                failed = failed || !e.valid;
            }
            for (std::size_t m = 0; m < slots && !failed; ++m) {
                dInnovation[j][m] = (e.innovations[m] - base.innovations[m]) / step;
                dVariance[j][m] = (e.variances[m] - base.variances[m]) / step;
            }
        }
        if (!failed) {
            std::fill(gradient.begin(), gradient.end(), 0.0);
            std::fill(dataHessian.begin(), dataHessian.end(), 0.0);
            for (std::size_t m = 0; m < slots; ++m) {
                const double nu = base.innovations[m];
                const double s = base.variances[m];
                bool usable = std::isfinite(nu) && std::isfinite(s);
                for (std::size_t j = 0; j < n; ++j) {
                    usable = usable && std::isfinite(dInnovation[j][m]) &&
                             std::isfinite(dVariance[j][m]);
                }
                if (usable) {
                    for (std::size_t i = 0; i < n; ++i) {
                        gradient[i] += 2.0 * nu / s * dInnovation[i][m] -
                                       nu * nu / (s * s) * dVariance[i][m] + dVariance[i][m] / s;
                        for (std::size_t j = 0; j < n; ++j) {
                            dataHessian[i * n + j] +=
                                2.0 * dInnovation[i][m] * dInnovation[j][m] / s +
                                dVariance[i][m] * dVariance[j][m] / (s * s);
                        }
                    }
                }
            }
            hessian = dataHessian;
            for (std::size_t i = 0; i < n; ++i) {
                for (std::size_t j = 0; j < n; ++j) {
                    gradient[i] += 2.0 * priorInformation[i * n + j] * (t[j] - priorMean[j]);
                    hessian[i * n + j] += 2.0 * priorInformation[i * n + j];
                }
            }
        }
    };

    bool stop = failed;
    for (int iteration = 0; iteration < options.maximumIterations && !stop; ++iteration) {
        linearize(current, theta);
        bool accepted = false;
        while (!failed && !accepted && damping < 1.0e10) {
            std::vector<double> damped = hessian;
            for (std::size_t i = 0; i < n; ++i) {
                damped[i * n + i] += damping * std::max(hessian[i * n + i], 1.0e-300);
            }
            std::vector<double> factor;
            if (!choleskyFactor(damped, n, factor)) {
                damping *= 10.0;
            } else {
                std::vector<double> negative(n);
                for (std::size_t i = 0; i < n; ++i) {
                    negative[i] = -gradient[i];
                }
                const auto step = choleskySolve(factor, n, negative);
                std::vector<double> candidate(n);
                for (std::size_t i = 0; i < n; ++i) {
                    candidate[i] = theta[i] + step[i];
                }
                candidate = clampBox(candidate);
                WindowEvaluation trial = evaluateAt(candidate);
                const double trialCost = trial.valid ? trial.cost + priorTerm(candidate)
                                                     : std::numeric_limits<double>::infinity();
                if (!failed && trialCost < cost) {
                    double largest = 0.0;
                    for (std::size_t i = 0; i < n; ++i) {
                        largest = std::max(largest, std::abs(candidate[i] - theta[i]) / scale[i]);
                    }
                    const double decrease = cost - trialCost;
                    theta = candidate;
                    current = std::move(trial);
                    cost = trialCost;
                    damping = std::max(damping / 3.0, 1.0e-9);
                    accepted = true;
                    result.iterations = iteration + 1;
                    if (decrease <= options.costTolerance * (1.0 + std::abs(cost)) ||
                        largest <= options.stepTolerance) {
                        result.converged = true;
                    }
                } else {
                    damping *= 10.0;
                }
            }
        }
        // No damped step lowers J any further: a stationary point to the
        // resolution of the finite differences.
        if (!accepted) {
            result.converged = true;
        }
        stop = !accepted || result.converged || failed;
    }

    if (!failed) {
        linearize(current, theta);
    }
    if (!failed) {
        result.parameters = theta;
        result.cost = cost;
        std::vector<double> half(n * n);
        for (std::size_t i = 0; i < n * n; ++i) {
            half[i] = 0.5 * hessian[i];
        }
        std::vector<double> factor;
        if (choleskyFactor(half, n, factor)) {
            result.covariance = choleskyInverse(factor, n);
        } else {
            failed = true;
        }
    }
    result.failed = failed;
    return result;
}

}  // namespace detail

// ---- Identifier -----------------------------------------------------------------

class OnlineStiffnessIdentifier {
public:
    // `vehicle`: the tractor and the nominal semitrailer (mass, inertia,
    // geometry, group radius), used until a mass estimate arrives; both
    // configurations must be representable. Without a usable `memory` entry
    // for `configuration` it starts from the tyre-data prior.
    OnlineStiffnessIdentifier(const Vehicle& vehicle, VehicleConfiguration configuration,
                              const OnlineIdentifierConfig& config = OnlineIdentifierConfig{},
                              const OnlineIdentifierMemory& memory = OnlineIdentifierMemory{});

    // Empty when the configuration and the vehicle are usable.
    [[nodiscard]] const std::string& validationError() const { return validationError_; }

    // Coupling state from the vehicle. A change carries D1f, D1r to the new
    // loads (S40a), starts a coupled semitrailer from the prior with the
    // nominal mass, restarts the regression and the windows and starts a new
    // generation.
    void setConfiguration(VehicleConfiguration configuration);
    // Total-mass estimate [kg]; ignored alone. With the semitrailer it sets
    // m2 = totalMass - m1, clamped (S40b), when an axle load moves by at
    // least loadChangeThreshold; the estimate is carried by (S40), the
    // regression restarts and a new generation starts. Feed only estimates
    // made after the last coupling change.
    void setTotalMass(double totalMass);
    // Sample times must strictly increase.
    void addSample(const Sample& sample);
    // Packets may come in any order; ignored alone.
    void addLidar(const LidarPacket& packet);

    // The evaluation at `time` (every publishPeriod, and right after a
    // restart) with its window solve inside: takeJob(time), runJob(),
    // handBack(), publish(time). An update when the published stiffness
    // changed by minimumRelativeChange, or restarted.
    [[nodiscard]] std::optional<OnlineIdentifierUpdate> poll(double time);

    // The window solve of the evaluation at `time` when one is due and the
    // window gates pass (section 9.4). Call it before publish(time) of the
    // same cycle: once publish(time) has evaluated, takeJob(time) finds no
    // evaluation due and returns nothing.
    [[nodiscard]] std::optional<OnlineWindowJob> takeJob(double time);
    // Thread-safe: any thread, also several at once; reads only `job`.
    [[nodiscard]] static OnlineWindowOutcome runJob(const OnlineWindowJob& job);
    // Makes the outcome the window candidate of the next evaluation. An
    // outcome of an older generation, or taken before one already handed
    // back, is discarded and counted; so is a waiting outcome when a newer
    // one or a new generation comes.
    void handBack(const OnlineWindowOutcome& outcome);
    // The evaluation at `time` when one is due: fusion (S39), the waiting
    // window candidate, bounds and rate limits (section 9.5).
    [[nodiscard]] std::optional<OnlineIdentifierUpdate> publish(double time);

    [[nodiscard]] const OnlineIdentifierStatus& status() const { return status_; }
    // Current vehicle with the applied semitrailer mass; m2 and i2 zero alone.
    [[nodiscard]] Vehicle vehicle() const;
    // What was learned, the current configuration's entry being the latest
    // fused estimate. Empty when the identifier is not usable.
    [[nodiscard]] OnlineIdentifierMemory memory() const;
    // Takes the usable entries of `memory` (the others are counted in
    // rejectedMemoryEntries); with one for the current configuration it
    // restarts from it as the constructor would (S40a). A new generation.
    void importMemory(const OnlineIdentifierMemory& memory);

private:
    struct Fusion {
        Vec3 candidate{};
        Vec3 variance{};
        bool steadyStateUsed{};
    };

    [[nodiscard]] bool coupled() const {
        return configuration_ == VehicleConfiguration::semitrailer;
    }
    [[nodiscard]] bool evaluationDue(double time) const;
    [[nodiscard]] Vehicle withSemitrailerMass(double totalMass) const;
    [[nodiscard]] bool admissible(const Vec3& coordinates) const;
    [[nodiscard]] Stiffness stiffnessAt(const Vec3& coordinates) const;
    [[nodiscard]] Vec3 coordinatesOf(const Stiffness& stiffness) const;
    void updateWheelbases(const Stiffness& stiffness);
    void start(const Vec3& coordinates, const Vec3& variance);
    void startFromPrior();
    // Start values of the current configuration from `source` carried to the
    // current loads (S40a); the semitrailer from the prior unless it may be
    // remembered and `source` has it. A degenerate carry (a D_i that the
    // differences of (S12) lose) starts from the prior instead.
    void startFrom(const StiffnessMemoryEntry& source, bool sourceHasSemitrailer);
    [[nodiscard]] bool usableEntry(const StiffnessMemoryEntry& entry,
                                   VehicleConfiguration configuration) const;
    [[nodiscard]] OnlineIdentifierMemory acceptMemory(const OnlineIdentifierMemory& memory);
    [[nodiscard]] StiffnessMemoryEntry current() const;
    [[nodiscard]] StiffnessMemoryEntry& entry(VehicleConfiguration configuration);
    // (S39): start values as prior, forgetting regression as the measurement;
    // l keeps its published value and variance.
    [[nodiscard]] Fusion fusion(const GradientEstimate& gradients) const;
    void newGeneration();

    OnlineIdentifierConfig config_{};
    std::string validationError_;
    OnlineIdentifierMemory memory_{};
    Vehicle nominal_{};
    Vehicle vehicle_{};
    Vec3 loads_{};
    VehicleConfiguration configuration_{};
    Vec3 anchor_{};  // start values at the current loads
    Vec3 anchorVariance_{};
    // Latest fused estimate before the publication limits; carried over a
    // coupling change.
    Vec3 fused_{};
    Vec3 fusedVariance_{};
    detail::GradientRegression regression_{};
    std::deque<Sample> samples_;
    std::deque<LidarPacket> lidar_;
    OnlineIdentifierStatus status_{};
    double lastWindowTime_{-1.0e300};
    double lastSampleTime_{-std::numeric_limits<double>::infinity()};
    bool restart_{true};
    std::optional<OnlineWindowOutcome> waiting_;
    std::uint64_t jobsTaken_{};
    std::uint64_t newestHandedBack_{};
};

// ---- Implementation ---------------------------------------------------------

inline std::string GradientRegressionConfig::validationError() const {
    std::ostringstream errors;
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << "gradient." << name << " must be finite and > 0; ";
        }
    };
    const auto nonNegative = [&errors](double value, const char* name) {
        if (!(value >= 0.0) || !std::isfinite(value)) {
            errors << "gradient." << name << " must be finite and >= 0; ";
        }
    };
    positive(steadinessWindow, "steadinessWindow");
    positive(maximumYawRateSpread, "maximumYawRateSpread");
    positive(maximumAccelerationSpread, "maximumAccelerationSpread");
    positive(maximumSpeedSpread, "maximumSpeedSpread");
    positive(minimumSpeed, "minimumSpeed");
    positive(maximumLateralAcceleration, "maximumLateralAcceleration");
    nonNegative(articulationSettling, "articulationSettling");
    nonNegative(lidarDelayJitter, "lidarDelayJitter");
    nonNegative(decimation, "decimation");
    if (!(forgettingTime > 0.0)) {
        errors << "gradient.forgettingTime must be > 0 (infinity for batch); ";
    }
    positive(accelerometerScale, "accelerometerScale");
    if (!std::isfinite(accelerometerBias) || !std::isfinite(yawRateBias)) {
        errors << "gradient biases must be finite; ";
    }
    positive(minimumWeight, "minimumWeight");
    nonNegative(minimumSideWeight, "minimumSideWeight");
    nonNegative(sideThreshold, "sideThreshold");
    return errors.str();
}

inline std::string PredictionErrorConfig::validationError() const {
    std::ostringstream errors;
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << "prediction." << name << " must be finite and > 0; ";
        }
    };
    const auto nonNegative = [&errors](double value, const char* name) {
        if (!(value >= 0.0) || !std::isfinite(value)) {
            errors << "prediction." << name << " must be finite and >= 0; ";
        }
    };
    positive(yawRateNoiseStd, "yawRateNoiseStd");
    positive(accelerationNoiseStd, "accelerationNoiseStd");
    positive(lidarNoiseStd, "lidarNoiseStd");
    nonNegative(lidarDelayJitterStd, "lidarDelayJitterStd");
    positive(accelerometerScale, "accelerometerScale");
    if (!std::isfinite(imuLeverArm)) {
        errors << "prediction.imuLeverArm must be finite; ";
    }
    nonNegative(disturbanceDensity, "disturbanceDensity");
    nonNegative(lateralVelocityDensity, "lateralVelocityDensity");
    nonNegative(yawRateDensity, "yawRateDensity");
    nonNegative(semitrailerYawRateDensity, "semitrailerYawRateDensity");
    positive(initialLateralVelocityStd, "initialLateralVelocityStd");
    positive(initialYawRateStd, "initialYawRateStd");
    positive(initialArticulationStd, "initialArticulationStd");
    positive(initialDisturbanceStd, "initialDisturbanceStd");
    positive(steeringOffsetStd, "steeringOffsetStd");
    positive(yawRateBiasStd, "yawRateBiasStd");
    positive(accelerationBiasStd, "accelerationBiasStd");
    positive(lidarOffsetStd, "lidarOffsetStd");
    bool finiteOffsets = true;
    for (const double offset : initialOffsets) {
        finiteOffsets = finiteOffsets && std::isfinite(offset);
    }
    if (!finiteOffsets) {
        errors << "prediction.initialOffsets must be finite; ";
    }
    positive(minimumSpeed, "minimumSpeed");
    nonNegative(delayLower, "delayLower");
    if (!(delayUpper >= delayLower) || !std::isfinite(delayUpper)) {
        errors << "prediction.delayUpper must be finite and >= delayLower; ";
    }
    return errors.str();
}

inline std::string ScoringOptions::validationError() const {
    std::ostringstream errors;
    if (maximumIterations < 1) {
        errors << "scoring.maximumIterations must be > 0; ";
    }
    if (!(initialDamping > 0.0) || !std::isfinite(initialDamping)) {
        errors << "scoring.initialDamping must be finite and > 0; ";
    }
    if (!(costTolerance >= 0.0) || !std::isfinite(costTolerance) || !(stepTolerance >= 0.0) ||
        !std::isfinite(stepTolerance)) {
        errors << "scoring tolerances must be finite and >= 0; ";
    }
    if (!(finiteDifferenceStep > 0.0) || !std::isfinite(finiteDifferenceStep)) {
        errors << "scoring.finiteDifferenceStep must be finite and > 0; ";
    }
    bool usable = true;
    for (const double value : scale) {
        usable = usable && value > 0.0 && std::isfinite(value);
    }
    for (const double value : lower) {
        usable = usable && !std::isnan(value);
    }
    for (const double value : upper) {
        usable = usable && !std::isnan(value);
    }
    for (std::size_t i = 0; i < std::min(lower.size(), upper.size()); ++i) {
        usable = usable && !(upper[i] < lower[i]);
    }
    if (!usable) {
        errors << "scoring.scale must be finite and > 0, lower and upper not NaN with lower <= "
                  "upper; ";
    }
    return errors.str();
}

inline std::string OnlineIdentifierConfig::validationError() const {
    std::ostringstream errors;
    errors << gradient.validationError() << prediction.validationError()
           << scoring.validationError() << prior.validationError();
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and > 0; ";
        }
    };
    const auto nonNegative = [&errors](double value, const char* name) {
        if (!(value >= 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and >= 0; ";
        }
    };
    positive(understeerGradientStdFloor, "understeerGradientStdFloor");
    positive(articulationGradientStdFloor, "articulationGradientStdFloor");
    positive(regressionStdFloor, "regressionStdFloor");
    positive(publishPeriod, "publishPeriod");
    nonNegative(minimumRelativeChange, "minimumRelativeChange");
    positive(maximumRelativeStep, "maximumRelativeStep");
    positive(maximumRelativeDeviation, "maximumRelativeDeviation");
    if (!(maximumRelativeDeviation < 1.0)) {
        errors << "maximumRelativeDeviation must be < 1; ";
    }
    positive(windowLength, "windowLength");
    positive(windowPeriod, "windowPeriod");
    positive(windowMinimumAccelerationStd, "windowMinimumAccelerationStd");
    if (!(windowInformationGain > 0.0) || !(windowInformationGain <= 1.0)) {
        errors << "windowInformationGain must lie in (0, 1]; ";
    }
    if (!(lidarDelay >= prediction.delayLower) || !(lidarDelay <= prediction.delayUpper)) {
        errors << "lidarDelay must lie in [prediction.delayLower, prediction.delayUpper]; ";
    }
    nonNegative(loadChangeThreshold, "loadChangeThreshold");
    nonNegative(loadChangeRelativeStd, "loadChangeRelativeStd");
    nonNegative(configurationChangeRelativeStd, "configurationChangeRelativeStd");
    positive(minimumSemitrailerMass, "minimumSemitrailerMass");
    if (!(maximumSemitrailerMass >= minimumSemitrailerMass) ||
        !std::isfinite(maximumSemitrailerMass)) {
        errors << "maximumSemitrailerMass must be finite and >= minimumSemitrailerMass; ";
    }
    return errors.str();
}

inline OnlineStiffnessIdentifier::OnlineStiffnessIdentifier(const Vehicle& vehicle,
                                                            VehicleConfiguration configuration,
                                                            const OnlineIdentifierConfig& config,
                                                            const OnlineIdentifierMemory& memory)
    : config_(config), nominal_(vehicle), vehicle_(vehicle), configuration_(configuration) {
    const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
    std::ostringstream errors;
    errors << config_.validationError()
           << CorneringStiffnessIdentifier::vehicleError(nominal_,
                                                         VehicleConfiguration::semitrailer);
    if (errors.str().empty()) {
        const auto coupledLoads = CorneringStiffnessIdentifier::axleLoads(nominal_);
        const auto aloneLoads = CorneringStiffnessIdentifier::tractorOnlyAxleLoads(nominal_);
        if (!positive(coupledLoads[0]) || !positive(coupledLoads[1]) ||
            !positive(coupledLoads[2]) || !positive(aloneLoads[0]) || !positive(aloneLoads[1])) {
            errors << "the static axle loads (S6), (S37a) of the nominal vehicle must be "
                      "positive; ";
        } else {
            errors << buildStiffnessPrior(nominal_, config_.prior).message
                   << buildTractorOnlyPrior(nominal_, config_.prior).message;
        }
    }
    validationError_ = errors.str();
    status_.configuration = configuration_;
    if (validationError_.empty()) {
        loads_ = CorneringStiffnessIdentifier::axleLoads(vehicle_, configuration_);
        regression_.configure(config_.gradient, config_.lidarDelay);
        memory_ = acceptMemory(memory);
        const auto& remembered = entry(configuration_);
        if (remembered.valid) {
            startFrom(remembered, coupled());
        } else {
            startFromPrior();
        }
        status_.lastEvaluationTime = -1.0e300;
    }
}

inline StiffnessMemoryEntry& OnlineStiffnessIdentifier::entry(VehicleConfiguration configuration) {
    return configuration == VehicleConfiguration::tractorOnly ? memory_.tractorOnly
                                                              : memory_.semitrailer;
}

inline StiffnessMemoryEntry OnlineStiffnessIdentifier::current() const {
    StiffnessMemoryEntry out;
    out.valid = true;
    out.loads = loads_;
    out.slip = {fused_[0] + fused_[2], fused_[2], fused_[2] - fused_[1]};
    out.variance = {fusedVariance_[0] + fusedVariance_[2], fusedVariance_[2],
                    fusedVariance_[1] + fusedVariance_[2]};
    if (!coupled()) {
        out.slip[2] = 0.0;
        out.variance[2] = 0.0;
    }
    return out;
}

inline OnlineIdentifierMemory OnlineStiffnessIdentifier::memory() const {
    OnlineIdentifierMemory out = memory_;
    if (validationError_.empty()) {
        (coupled() ? out.semitrailer : out.tractorOnly) = current();
    }
    return out;
}

// Finite, loads > 0 where used, D_i > 0, variances >= 0, and the tyre model
// gives D_i at those loads (the carry (S40a) divides by it).
inline bool OnlineStiffnessIdentifier::usableEntry(const StiffnessMemoryEntry& candidate,
                                                   VehicleConfiguration configuration) const {
    const bool alone = configuration == VehicleConfiguration::tractorOnly;
    bool usable = true;
    for (std::size_t i = 0; i < 3; ++i) {
        const bool used = i < 2 || !alone;
        usable = usable && std::isfinite(candidate.loads[i]) && std::isfinite(candidate.slip[i]) &&
                 std::isfinite(candidate.variance[i]) && candidate.variance[i] >= 0.0 &&
                 (used ? candidate.loads[i] > 0.0 && candidate.slip[i] > 0.0
                       : candidate.loads[i] >= 0.0 && candidate.slip[i] >= 0.0);
    }
    if (usable) {
        const auto prior = priorSlipPerLateralAcceleration(candidate.loads, config_.prior);
        usable = prior[0] > 0.0 && std::isfinite(prior[0]) && prior[1] > 0.0 &&
                 std::isfinite(prior[1]) && std::isfinite(prior[2]) && (alone || prior[2] > 0.0);
    }
    return usable;
}

inline OnlineIdentifierMemory OnlineStiffnessIdentifier::acceptMemory(
    const OnlineIdentifierMemory& memory) {
    OnlineIdentifierMemory out;
    if (memory.tractorOnly.valid) {
        if (usableEntry(memory.tractorOnly, VehicleConfiguration::tractorOnly)) {
            out.tractorOnly = memory.tractorOnly;
        } else {
            ++status_.rejectedMemoryEntries;
        }
    }
    if (memory.semitrailer.valid) {
        if (usableEntry(memory.semitrailer, VehicleConfiguration::semitrailer)) {
            out.semitrailer = memory.semitrailer;
        } else {
            ++status_.rejectedMemoryEntries;
        }
    }
    return out;
}

inline void OnlineStiffnessIdentifier::importMemory(const OnlineIdentifierMemory& memory) {
    if (validationError_.empty()) {
        const auto imported = acceptMemory(memory);
        if (imported.tractorOnly.valid) {
            memory_.tractorOnly = imported.tractorOnly;
        }
        if (imported.semitrailer.valid) {
            memory_.semitrailer = imported.semitrailer;
        }
        const auto& own = coupled() ? imported.semitrailer : imported.tractorOnly;
        if (own.valid) {
            startFrom(own, coupled());
        }
        newGeneration();
    }
}

inline void OnlineStiffnessIdentifier::newGeneration() {
    ++status_.generation;
    if (waiting_) {
        ++status_.discardedWindows;
        waiting_.reset();
    }
}

inline Vehicle OnlineStiffnessIdentifier::vehicle() const {
    Vehicle out = vehicle_;
    if (!coupled()) {
        out.m2 = 0.0;
        out.i2 = 0.0;
    }
    return out;
}

inline Vehicle OnlineStiffnessIdentifier::withSemitrailerMass(double totalMass) const {
    Vehicle out = nominal_;
    out.m2 = std::clamp(totalMass - nominal_.m1, config_.minimumSemitrailerMass,
                        config_.maximumSemitrailerMass);
    out.i2 = nominal_.i2 * out.m2 / nominal_.m2;
    return out;
}

inline bool OnlineStiffnessIdentifier::admissible(const Vec3& coordinates) const {
    return coordinatesAdmissible(coordinates, configuration_);
}

inline Stiffness OnlineStiffnessIdentifier::stiffnessAt(const Vec3& coordinates) const {
    Stiffness stiffness;
    if (coupled()) {
        stiffness = stiffnessFromCoordinates(loads_, coordinates);
    } else {
        stiffness.tractorFront =
            loads_[0] / (kStiffnessGravity * (coordinates[0] + coordinates[2]));
        stiffness.tractorRear = loads_[1] / (kStiffnessGravity * coordinates[2]);
    }
    return stiffness;
}

inline Vec3 OnlineStiffnessIdentifier::coordinatesOf(const Stiffness& stiffness) const {
    Vec3 coordinates{};
    if (coupled()) {
        coordinates = coordinatesFromStiffness(loads_, stiffness);
    } else {
        const double front = loads_[0] / (kStiffnessGravity * stiffness.tractorFront);
        const double rear = loads_[1] / (kStiffnessGravity * stiffness.tractorRear);
        coordinates = {front - rear, 0.0, rear};
    }
    return coordinates;
}

// Equivalent wheelbases of the regression from the published stiffness:
// (S14) with the semitrailer, (S37c) alone. Without positive finite stiffness
// the coupled arms stay geometric and the tractor alone keeps its last arm.
inline void OnlineStiffnessIdentifier::updateWheelbases(const Stiffness& stiffness) {
    if (coupled()) {
        double tractor = vehicle_.a1 + vehicle_.b1;
        double articulation = vehicle_.a2 + vehicle_.b2 - (vehicle_.b1 - vehicle_.d1);
        if (stiffness.tractorFront > 0.0 && stiffness.tractorRear > 0.0 &&
            stiffness.semitrailer > 0.0) {
            const auto equivalent = equivalentWheelbases(vehicle_, stiffness);
            if (std::isfinite(equivalent.tractor) && std::isfinite(equivalent.articulation)) {
                tractor = equivalent.tractor;
                articulation = equivalent.articulation;
            }
        }
        regression_.setWheelbases(tractor, articulation);
    } else {
        const double tractor = tractorOnlyEquivalentWheelbase(vehicle_, stiffness);
        if (tractor > 0.0 && std::isfinite(tractor)) {
            regression_.setWheelbases(tractor, 0.0);
        }
    }
}

inline void OnlineStiffnessIdentifier::start(const Vec3& coordinates, const Vec3& variance) {
    anchor_ = coordinates;
    anchorVariance_ = {
        std::max(variance[0],
                 config_.understeerGradientStdFloor * config_.understeerGradientStdFloor),
        std::max(variance[1],
                 config_.articulationGradientStdFloor * config_.articulationGradientStdFloor),
        variance[2]};
    fused_ = anchor_;
    fusedVariance_ = anchorVariance_;
    status_.configuration = configuration_;
    status_.semitrailerMass = coupled() ? vehicle_.m2 : 0.0;
    status_.coordinates = anchor_;
    status_.stiffness = stiffnessAt(anchor_);
    status_.slipLevelVariance = anchorVariance_[2];
    regression_.reset();
    updateWheelbases(status_.stiffness);
    samples_.clear();
    lidar_.clear();
    restart_ = true;
}

inline void OnlineStiffnessIdentifier::startFromPrior() {
    const auto prior = coupled() ? buildStiffnessPrior(vehicle_, config_.prior)
                                 : buildTractorOnlyPrior(vehicle_, config_.prior);
    start(prior.coordinates, {prior.coordinateCovariance[0][0], prior.coordinateCovariance[1][1],
                              prior.coordinateCovariance[2][2]});
}

inline void OnlineStiffnessIdentifier::startFrom(const StiffnessMemoryEntry& source,
                                                 bool sourceHasSemitrailer) {
    const auto before = priorSlipPerLateralAcceleration(source.loads, config_.prior);
    const auto after = priorSlipPerLateralAcceleration(loads_, config_.prior);
    const double s = config_.configurationChangeRelativeStd;
    const auto carry = [&](std::size_t axle, double& slipOut, double& varianceOut) {
        const double ratio = after[axle] / before[axle];
        slipOut = source.slip[axle] * ratio;
        varianceOut = source.variance[axle] * ratio * ratio + s * s * slipOut * slipOut;
    };
    double front = 0.0;
    double frontVariance = 0.0;
    double rear = 0.0;
    double rearVariance = 0.0;
    carry(0, front, frontVariance);
    carry(1, rear, rearVariance);
    Vec3 coordinates{front - rear, 0.0, rear};
    Vec3 variance{frontVariance + rearVariance, 0.0, rearVariance};
    if (coupled()) {
        double semitrailer = 0.0;
        double semitrailerVariance = 0.0;
        if (config_.rememberSemitrailer && sourceHasSemitrailer) {
            carry(2, semitrailer, semitrailerVariance);
        } else {
            // A coupled semitrailer may be another one: it starts from the prior.
            const auto prior = buildStiffnessPrior(vehicle_, config_.prior);
            semitrailer = loads_[2] / (kStiffnessGravity * prior.stiffness.semitrailer);
            semitrailerVariance = std::pow(config_.prior.relativeStd * semitrailer, 2);
        }
        coordinates[1] = rear - semitrailer;
        variance[1] = rearVariance + semitrailerVariance;
    }
    const Stiffness stiffness = stiffnessAt(coordinates);
    const bool usable = admissible(coordinates) && std::isfinite(stiffness.tractorFront) &&
                        std::isfinite(stiffness.tractorRear) &&
                        std::isfinite(stiffness.semitrailer);
    if (usable) {
        start(coordinates, variance);
    } else {
        startFromPrior();
    }
}

inline void OnlineStiffnessIdentifier::setConfiguration(VehicleConfiguration configuration) {
    if (validationError_.empty() && configuration != configuration_) {
        // Remember the latest fused estimate of the configuration being left.
        const auto leaving = current();
        entry(configuration_) = leaving;
        configuration_ = configuration;
        // The mass estimate before coupling describes the tractor alone; the
        // nominal semitrailer stands until the next estimate.
        vehicle_ = nominal_;
        loads_ = CorneringStiffnessIdentifier::axleLoads(vehicle_, configuration_);
        const auto& remembered = entry(configuration_);
        if (remembered.valid) {
            startFrom(remembered, coupled());
        } else {
            startFrom(leaving, false);
        }
        ++status_.configurationChanges;
        newGeneration();
    }
}

inline void OnlineStiffnessIdentifier::setTotalMass(double totalMass) {
    const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
    if (validationError_.empty() && !positive(totalMass)) {
        ++status_.rejectedMasses;
    } else if (validationError_.empty() && coupled()) {
        const Vehicle loaded = withSemitrailerMass(totalMass);
        const auto newLoads = CorneringStiffnessIdentifier::axleLoads(loaded);
        const auto relative = [](double a, double b) { return std::abs(a - b) / b; };
        if (!positive(newLoads[0]) || !positive(newLoads[1]) || !positive(newLoads[2])) {
            ++status_.rejectedMasses;
        } else if (!(std::max({relative(newLoads[0], loads_[0]), relative(newLoads[1], loads_[1]),
                               relative(newLoads[2], loads_[2])}) < config_.loadChangeThreshold)) {
            // (S40): each D_i scaled by the prior's prediction of its load change.
            const auto slipBefore = priorSlipPerLateralAcceleration(loads_, config_.prior);
            const auto slipAfter = priorSlipPerLateralAcceleration(newLoads, config_.prior);
            const auto transfer = [&slipBefore, &slipAfter](const Vec3& c) {
                const double front = (c[0] + c[2]) * slipAfter[0] / slipBefore[0];
                const double rear = c[2] * slipAfter[1] / slipBefore[1];
                const double semitrailer = (c[2] - c[1]) * slipAfter[2] / slipBefore[2];
                return Vec3{front - rear, rear - semitrailer, rear};
            };
            bool computable = true;
            for (std::size_t i = 0; i < 3; ++i) {
                computable = computable && positive(slipBefore[i]) && positive(slipAfter[i]);
            }
            const Vec3 published = transfer(status_.coordinates);
            const Stiffness publishedStiffness = stiffnessFromCoordinates(newLoads, published);
            computable = computable && coordinatesAdmissible(published) &&
                         positive(publishedStiffness.tractorFront) &&
                         positive(publishedStiffness.tractorRear) &&
                         positive(publishedStiffness.semitrailer);
            if (!computable) {
                ++status_.rejectedMasses;
            } else {
                status_.coordinates = published;
                anchor_ = transfer(anchor_);
                fused_ = transfer(fused_);
                // The transfer itself is uncertain: s_L on each D_i, mapped
                // to (K_us, K_ar, l) with the diagonal of Pi (S12).
                const double s = config_.loadChangeRelativeStd;
                const double vFront = std::pow(s * (anchor_[0] + anchor_[2]), 2);
                const double vRear = std::pow(s * anchor_[2], 2);
                const double vSemitrailer = std::pow(s * (anchor_[2] - anchor_[1]), 2);
                anchorVariance_[0] += vFront + vRear;
                anchorVariance_[1] += vRear + vSemitrailer;
                anchorVariance_[2] += vRear;
                status_.slipLevelVariance += vRear;
                fusedVariance_[0] += vFront + vRear;
                fusedVariance_[1] += vRear + vSemitrailer;
                fusedVariance_[2] += vRear;
                regression_.reset();
                vehicle_ = loaded;
                loads_ = newLoads;
                status_.semitrailerMass = vehicle_.m2;
                updateWheelbases(stiffnessFromCoordinates(loads_, status_.coordinates));
                restart_ = true;
                ++status_.payloadChanges;
                newGeneration();
            }
        }
    }
}

inline void OnlineStiffnessIdentifier::addSample(const Sample& sample) {
    const bool finite = std::isfinite(sample.time) && std::isfinite(sample.steering) &&
                        std::isfinite(sample.yawRate) &&
                        std::isfinite(sample.lateralAcceleration) && std::isfinite(sample.speed);
    if (validationError_.empty() && (!finite || !(sample.time > lastSampleTime_))) {
        ++status_.rejectedSamples;
    } else if (validationError_.empty()) {
        lastSampleTime_ = sample.time;
        regression_.addSample(sample);
        if (config_.windowEnabled) {
            samples_.push_back(sample);
            const double oldest = sample.time - config_.windowLength - 1.0;
            while (!samples_.empty() && samples_.front().time < oldest) {
                samples_.pop_front();
            }
            while (!lidar_.empty() && lidar_.front().arrivalTime < oldest) {
                lidar_.pop_front();
            }
        }
    }
}

inline void OnlineStiffnessIdentifier::addLidar(const LidarPacket& packet) {
    const bool finite = std::isfinite(packet.arrivalTime) && std::isfinite(packet.articulation);
    if (validationError_.empty() && !finite) {
        ++status_.rejectedPackets;
    } else if (validationError_.empty() && coupled()) {
        regression_.addLidar(packet);
        if (config_.windowEnabled) {
            lidar_.push_back(packet);
        }
    }
}

inline bool OnlineStiffnessIdentifier::evaluationDue(double time) const {
    return restart_ || !(time - status_.lastEvaluationTime < config_.publishPeriod);
}

inline OnlineStiffnessIdentifier::Fusion OnlineStiffnessIdentifier::fusion(
    const GradientEstimate& gradients) const {
    Fusion out;
    out.candidate = anchor_;
    out.candidate[2] = status_.coordinates[2];
    out.variance = {anchorVariance_[0], anchorVariance_[1], status_.slipLevelVariance};
    const double regressionFloor = config_.regressionStdFloor * config_.regressionStdFloor;
    if (gradients.steering.valid) {
        detail::fuse(out.candidate[0], out.variance[0], gradients.steering.gradient,
                     std::max(gradients.steering.covariance[1][1], regressionFloor));
        out.steadyStateUsed = true;
    }
    if (coupled() && gradients.articulation.valid) {
        detail::fuse(out.candidate[1], out.variance[1], gradients.articulation.gradient,
                     std::max(gradients.articulation.covariance[1][1], regressionFloor));
        out.steadyStateUsed = true;
    }
    return out;
}

inline std::optional<OnlineWindowJob> OnlineStiffnessIdentifier::takeJob(double time) {
    std::optional<OnlineWindowJob> job;
    if (validationError_.empty() && config_.windowEnabled && std::isfinite(time) &&
        evaluationDue(time) && !(time - lastWindowTime_ < config_.windowPeriod)) {
        std::vector<Sample> window;
        for (const auto& s : samples_) {
            if (s.time >= time - config_.windowLength && s.time <= time) {
                window.push_back(s);
            }
        }
        bool excited = window.size() >= 40 &&
                       !(window.back().time - window.front().time < 0.8 * config_.windowLength);
        if (excited) {
            double mean = 0.0;
            for (const auto& s : window) {
                mean += s.lateralAcceleration;
            }
            mean /= static_cast<double>(window.size());
            double spread = 0.0;
            for (const auto& s : window) {
                spread += (s.lateralAcceleration - mean) * (s.lateralAcceleration - mean);
            }
            spread = std::sqrt(spread / static_cast<double>(window.size()));
            excited = !(spread < config_.windowMinimumAccelerationStd);
        }
        if (excited) {
            lastWindowTime_ = time;
            ++status_.windowSolves;
            const Fusion startPoint = fusion(regression_.estimate());
            job.emplace();
            job->generation = status_.generation;
            job->sequence = ++jobsTaken_;
            job->configuration = configuration_;
            job->time = time;
            job->vehicle = vehicle_;
            job->prediction = config_.prediction;
            job->scoring = config_.scoring;
            job->lidarDelay = config_.lidarDelay;
            job->informationGain = config_.windowInformationGain;
            job->start = startPoint.candidate;
            job->variance = startPoint.variance;
            job->samples = std::move(window);
            job->lidar.assign(lidar_.begin(), lidar_.end());
        }
    }
    return job;
}

// The prior of the solve is the start with the diagonal of its variances
// (correlations ignored), the lidar delay fixed at its nominal value; the
// solve is accepted when it converges, shrinks std(l) by informationGain and
// stays admissible (section 9.4).
inline OnlineWindowOutcome OnlineStiffnessIdentifier::runJob(const OnlineWindowJob& job) {
    const auto clock = std::chrono::steady_clock::now();
    OnlineWindowOutcome outcome;
    outcome.generation = job.generation;
    outcome.sequence = job.sequence;
    outcome.configuration = job.configuration;
    outcome.coordinates = job.start;
    outcome.variance = job.variance;
    const bool alone = job.configuration == VehicleConfiguration::tractorOnly;
    // Window parameters: (K_us, K_ar, l) coupled, (K_us, l) alone.
    const std::vector<std::size_t> index =
        alone ? std::vector<std::size_t>{0, 2} : std::vector<std::size_t>{0, 1, 2};
    const std::size_t n = index.size();
    std::vector<double> mean(n);
    std::vector<double> information(n * n, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
        mean[i] = job.start[index[i]];
        information[i * n + i] = 1.0 / job.variance[index[i]];
    }
    ScoringOptions scoring = job.scoring;
    if (scoring.scale.empty()) {
        scoring.scale.resize(n);
        for (std::size_t i = 0; i < n; ++i) {
            scoring.scale[i] = std::sqrt(job.variance[index[i]]);
        }
    }
    detail::ScoringResult solved;
    if (alone) {
        const detail::TractorWindowProblem problem(job.vehicle, job.samples, job.lidar,
                                                   job.prediction);
        solved.failed = !problem.usable();
        if (problem.usable()) {
            solved = detail::fisherScoring(
                [&problem](const std::vector<double>& t) {
                    return problem.evaluate({t[0], 0.0, t[1]});
                },
                mean, mean, information, scoring);
        }
    } else {
        const detail::CoupledWindowProblem problem(job.vehicle, job.samples, job.lidar,
                                                   job.prediction);
        const double delay = job.lidarDelay;
        solved.failed = !problem.usable();
        if (problem.usable()) {
            solved = detail::fisherScoring(
                [&problem, delay](const std::vector<double>& t) {
                    return problem.evaluate({t[0], t[1], t[2]}, delay);
                },
                mean, mean, information, scoring);
        }
    }
    outcome.solved = !solved.failed;
    outcome.converged = outcome.solved && solved.converged;
    outcome.iterations = solved.iterations;
    outcome.evaluations = solved.evaluations;
    if (outcome.converged) {
        const double posterior = solved.covariance[n * n - 1];
        const Vec3 solution{solved.parameters[0], alone ? 0.0 : solved.parameters[1],
                            solved.parameters[n - 1]};
        if (std::sqrt(posterior) < job.informationGain * std::sqrt(job.variance[2]) &&
            coordinatesAdmissible(solution, job.configuration)) {
            outcome.accepted = true;
            outcome.coordinates = solution;
            for (std::size_t i = 0; i < n; ++i) {
                outcome.variance[index[i]] = solved.covariance[i * n + i];
            }
        }
    }
    outcome.computeSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - clock).count();
    return outcome;
}

inline void OnlineStiffnessIdentifier::handBack(const OnlineWindowOutcome& outcome) {
    if (validationError_.empty()) {
        status_.lastWindowComputeSeconds = outcome.computeSeconds;
        status_.windowComputeSeconds += outcome.computeSeconds;
        if (outcome.generation != status_.generation || outcome.configuration != configuration_ ||
            outcome.sequence <= newestHandedBack_ || outcome.sequence > jobsTaken_) {
            ++status_.discardedWindows;
        } else {
            if (waiting_) {
                ++status_.discardedWindows;
            }
            newestHandedBack_ = outcome.sequence;
            waiting_ = outcome;
        }
    }
}

inline std::optional<OnlineIdentifierUpdate> OnlineStiffnessIdentifier::publish(double time) {
    std::optional<OnlineIdentifierUpdate> update;
    if (validationError_.empty() && !std::isfinite(time)) {
        ++status_.rejectedEvaluations;
    } else if (validationError_.empty() && evaluationDue(time)) {
        status_.lastEvaluationTime = time;
        status_.gradients = regression_.estimate();
        Fusion result = fusion(status_.gradients);
        bool windowUsed = false;
        if (waiting_ && waiting_->accepted) {
            result.candidate = waiting_->coordinates;
            result.variance[0] = waiting_->variance[0];
            result.variance[2] = waiting_->variance[2];
            if (coupled()) {
                result.variance[1] = waiting_->variance[1];
            }
            windowUsed = true;
            ++status_.windowAccepted;
            status_.slipLevelVariance = result.variance[2];
        }
        waiting_.reset();
        if (admissible(result.candidate)) {
            fused_ = result.candidate;
            fusedVariance_ = result.variance;
            // Rate limit against the published value and bound against the
            // start values at the current loads, axle by axle.
            const Stiffness target = stiffnessAt(result.candidate);
            const Stiffness reference = stiffnessAt(anchor_);
            const Stiffness published = restart_ ? reference : status_.stiffness;
            const auto limit = [this](double wanted, double last, double anchor) {
                const double stepped =
                    std::clamp(wanted, last * (1.0 - config_.maximumRelativeStep),
                               last * (1.0 + config_.maximumRelativeStep));
                return std::clamp(stepped, anchor * (1.0 - config_.maximumRelativeDeviation),
                                  anchor * (1.0 + config_.maximumRelativeDeviation));
            };
            Stiffness next;
            next.tractorFront =
                limit(target.tractorFront, published.tractorFront, reference.tractorFront);
            next.tractorRear =
                limit(target.tractorRear, published.tractorRear, reference.tractorRear);
            if (coupled()) {
                next.semitrailer =
                    limit(target.semitrailer, published.semitrailer, reference.semitrailer);
            }
            const auto relative = [](double a, double b) { return std::abs(a - b) / b; };
            double change = std::max(relative(next.tractorFront, status_.stiffness.tractorFront),
                                     relative(next.tractorRear, status_.stiffness.tractorRear));
            if (coupled()) {
                change =
                    std::max(change, relative(next.semitrailer, status_.stiffness.semitrailer));
            }
            if (restart_ || !(change < config_.minimumRelativeChange)) {
                update = OnlineIdentifierUpdate{time,
                                                configuration_,
                                                next,
                                                coordinatesOf(next),
                                                result.steadyStateUsed,
                                                windowUsed,
                                                restart_};
                status_.stiffness = next;
                status_.coordinates = update->coordinates;
                updateWheelbases(next);
                ++status_.publications;
                restart_ = false;
            }
        }
    }
    return update;
}

inline std::optional<OnlineIdentifierUpdate> OnlineStiffnessIdentifier::poll(double time) {
    const auto job = takeJob(time);
    if (job) {
        handBack(runJob(*job));
    }
    return publish(time);
}

}  // namespace csi
