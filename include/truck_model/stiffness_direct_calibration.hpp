#pragma once

#include "truck_model/articulated_vehicle.hpp"
#include "truck_model/particle_swarm.hpp"
#include "truck_model/stiffness_data.hpp"
#include "truck_model/stiffness_model.hpp"

#include <array>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

// Recommended offline calibration of docs/5 (chapter 6): a particle swarm
// searches theta = [ln C1f, ln C1r, ln C2r] against the open-loop output error
// of (K27) simulated from straight running over each whole test segment; the
// lidar is compared at its arrival time minus the known mean delay. Offsets
// come from the straight lead-in of every segment; the accelerometer scale and
// bias are solved in closed form. No prior, no steady-state regression, no
// Kalman filter.
namespace truck_model {

[[nodiscard]] inline SwarmOptions defaultDirectSwarm() {
    SwarmOptions options;
    options.particles = 32;
    options.iterations = 150;
    // In -2 ln L; the Levenberg-Marquardt refinement finishes the descent.
    options.stallIterations = 25;
    options.stallTolerance = 1.0;
    options.absoluteStall = true;
    return options;
}

struct DirectCalibrationConfig {
    // Every segment must start with at least this much straight running: the
    // simulation starts from the zero state there, and the steering offset is
    // the mean over these lead-ins. [s]
    double leadIn{2.0};
    // Sensor noise, one sigma. [rad/s], [m/s^2], [rad], [s]
    double yawRateNoiseStd{0.1 * 0.017453292519943295};
    double accelerationNoiseStd{0.05};
    double lidarNoiseStd{0.5 * 0.017453292519943295};
    double lidarDelayJitterStd{0.0866};  // (tau_max - tau_min) / sqrt(12)
    // true: every channel's variance is scaled by its maximum-likelihood
    // factor for each candidate, so only the lidar noise / jitter ratio of
    // the values above matters. false: they are the weights as given.
    bool estimateNoiseLevels{false};
    // true: gyro bias and lidar offset in closed form over all data for each
    // candidate. false: means over the lead-ins, which then must be longer
    // than maximumLidarDelay.
    bool fitOutputOffsets{false};
    // Huber threshold of the normalized lidar error against gross detection
    // errors; 0 keeps the quadratic criterion.
    double lidarHuberThreshold{0.0};
    bool useAccelerometer{true};
    double imuLeverArm{0.0};          // IMU ahead of the tractor CG [m]
    // Known mean lidar delay: the sensor specification, or 0 when the packets
    // carry their scan instant. [s]
    double lidarDelay{0.25};
    // Upper bound of the true delay; sets which packets are compared and the
    // lead-in window of the lidar offset (and the search range when the
    // delay is searched). [s]
    double maximumLidarDelay{0.6};
    // Optional: search the mean delay in [0, maximumLidarDelay] as a fourth
    // element of theta instead of using lidarDelay.
    bool estimateLidarDelay{false};
    // false: yawRateBias below (e.g. a standstill calibration) is used.
    bool estimateYawRateBias{true};
    double yawRateBias{};             // [rad/s]
    // Search box of the axle cornering coefficient C / W. [1/rad]
    double minimumCoefficient{2.0};
    double maximumCoefficient{12.0};
    double minimumSpeed{3.0};         // (K27) scheduling floor [m/s]
    SwarmOptions swarm{defaultDirectSwarm()};
    // Levenberg-Marquardt iterations on the weighted errors from the swarm
    // optimum, which the swarm alone can leave short of the bottom of a
    // narrow valley; 0 keeps the swarm optimum.
    std::size_t refinementIterations{10};

    [[nodiscard]] std::string validationError() const;
};

// Steering offset from the straight lead-ins; gyro bias and lidar offset from
// the lead-ins, given, or fitted (then the values at the optimum).
struct DirectOffsets {
    double steering{};   // delta0 [rad]
    double yawRate{};    // b_r [rad/s]
    double lidar{};      // phi0 [rad]
    std::size_t leadInSamples{};
    std::size_t leadInPackets{};
};

// Means over the lead-in of one segment.
struct DirectLeadIn {
    double steering{};   // [rad]
    double yawRate{};    // [rad/s]
    std::size_t samples{};
};

struct OutputErrorEvaluation {
    bool valid{};
    // sum(2 rho(z) + ln(lambda S)) over all compared measurements, z = e /
    // sqrt(lambda S); rho(z) = z^2 / 2, Huber on the lidar if configured.
    double cost{std::numeric_limits<double>::infinity()};
    // Per channel (yaw rate, lidar, accelerometer): sum of e^2 / S with the
    // configured S, count, and the fitted variance factor lambda.
    std::array<double, 3> channelSquares{};
    std::array<std::size_t, 3> channelCount{};
    std::array<double, 3> noiseScale{1.0, 1.0, 1.0};
    double accelerometerScale{1.0};
    double accelerometerBias{};
    double yawRateBias{};
    double lidarOffset{};
    // Errors and their effective variances lambda S / w (w the Huber weight)
    // in a fixed slot order: yaw-rate samples, lidar packets, accelerometer
    // samples; and per segment the channel sums of e^2 / S and counts.
    // Filled when requested.
    std::vector<double> errors;
    std::vector<double> variances;
    std::vector<std::array<double, 3>> segmentSquares;
    std::vector<std::array<std::size_t, 3>> segmentCounts;
};

// The output-error criterion of docs/5 sections 6.3-6.5 on a fixed data set.
class OutputErrorProblem {
public:
    OutputErrorProblem(const Parameters& vehicle,
                       std::vector<IdentificationSegment> segments,
                       const DirectCalibrationConfig& config);

    [[nodiscard]] OutputErrorEvaluation evaluate(
        const CorneringStiffness& stiffness,
        double lidarDelay,
        bool keepErrors = false) const;

    // Fitted offsets are 0 here; evaluate() returns them.
    [[nodiscard]] const DirectOffsets& offsets() const noexcept;
    [[nodiscard]] const std::vector<DirectLeadIn>& leadIns() const noexcept;
    [[nodiscard]] const AxleLoads& loads() const noexcept;
    [[nodiscard]] std::size_t slots() const noexcept;

private:
    struct Segment {
        std::vector<double> time;      // from the segment start [s]
        std::vector<double> speed;     // [m/s], floored at minimumSpeed
        std::vector<double> input;     // delta_m - delta0 [rad]
        std::vector<double> yawRate;   // r1_m - b_r (0 when fitted) [rad/s]
        std::vector<double> lateral;   // a_m [m/s^2]
        std::vector<double> arrival;   // lidar arrival from the start [s]
        std::vector<double> lidar;     // phi_m - phi0 (0 when fitted) [rad]
    };

    Parameters vehicle_{};
    AxleLoads loads_{};
    DirectCalibrationConfig config_{};
    DirectOffsets offsets_{};
    bool fitYawRateBias_{};
    bool fitLidarOffset_{};
    std::vector<DirectLeadIn> leadIns_;
    std::vector<Segment> segments_;
    std::size_t slots_{};
};

struct DirectSegmentDiagnostics {
    // (S36) of this segment per channel at the optimum.
    std::array<double, 3> normalizedResidual{};
    // Lead-in mean of the steering minus delta0, of the yaw rate minus b_r:
    // near zero when the segment really starts in straight running.
    double leadInSteering{};  // [rad]
    double leadInYawRate{};   // [rad/s]
};

struct DirectCalibrationResult {
    CorneringStiffness stiffness{};
    // Statistical 1-sigma of ln C1f, ln C1r, ln C2r (relative stiffness
    // errors) from the Gauss-Newton information at the optimum: asymptotic
    // for a correct model and white noise; it does not contain the bias that
    // model error causes (docs/5 section 6.7).
    std::array<double, 3> relativeStd{};
    // Same information mapped to (K1, K2, l): input of the online adapter.
    StiffnessCoordinates coordinates{};
    Matrix<3, 3> coordinateCovariance{};
    double lidarDelay{};
    double lidarDelayStd{};
    DirectOffsets offsets{};
    double accelerometerScale{1.0};
    double accelerometerBias{};
    // RMS of e / sqrt(S) per channel (yaw rate, lidar, accelerometer): about
    // 1 when the model and the noise specification fit the data.
    std::array<double, 3> normalizedResidual{};
    // Fitted factor of each channel's noise std (1 when not estimated).
    std::array<double, 3> noiseScale{1.0, 1.0, 1.0};
    std::vector<DirectSegmentDiagnostics> segments;
    double cost{};
    double swarmCost{};  // J at the swarm optimum, before the refinement
    std::size_t evaluations{};
    std::size_t iterations{};
    std::size_t refinementSteps{};  // accepted Levenberg-Marquardt steps
    std::vector<double> swarmHistory;  // best cost after each swarm iteration
};

[[nodiscard]] DirectCalibrationResult calibrateCorneringStiffnessDirect(
    const Parameters& vehicle,
    const std::vector<IdentificationSegment>& segments,
    const DirectCalibrationConfig& config = {});

}  // namespace truck_model
