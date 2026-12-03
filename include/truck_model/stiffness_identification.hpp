#pragma once

#include "truck_model/articulated_vehicle.hpp"
#include "truck_model/dense_linear_algebra.hpp"
#include "truck_model/particle_swarm.hpp"
#include "truck_model/steady_state_gradient.hpp"
#include "truck_model/stiffness_data.hpp"
#include "truck_model/stiffness_model.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <vector>

// Schemes C and D of docs/5 (appendix B.3 and B.4): window prediction-error
// identification of (K1, K2, l) and optionally the lidar delay.
//
// For a candidate parameter vector the (K27) model, augmented with a lateral
// disturbance field and the four sensor offsets, is run as a Kalman filter
// over the recorded inputs; the cost is the Gaussian negative log-likelihood
// of its innovations (B27). The sum of normalized squared innovations equals
// the minimum over all state trajectories of the batch least-squares cost of
// the window (B30), so this is the sliding-window batch estimator of scheme D
// with the states profiled out. Fisher scoring refines it locally; particle
// swarm optimization searches it globally (scheme C).
namespace truck_model {

struct PredictionErrorConfig {
    // Sensor noise, one sigma.
    double yawRateNoiseStd{0.1 * 0.017453292519943295};  // [rad/s]
    double accelerationNoiseStd{0.05};                   // [m/s^2]
    double lidarNoiseStd{0.5 * 0.017453292519943295};    // [rad]
    // Spread of (true delay - assumed delay); inflates the lidar variance by
    // phiDot^2 * jitter^2 (B23). Uniform 100-400 ms gives 0.3/sqrt(12).
    double lidarDelayJitterStd{0.0866};                  // [s]
    bool useAccelerometer{true};
    // a_meas = scale * specific force + bias; the scale comes from scheme B.
    double accelerometerScale{1.0};
    double imuLeverArm{0.0};  // IMU ahead of the tractor CG [m]

    // Continuous process-noise densities. For identification they must stay at
    // the level of genuine model error: a large density lets the filter
    // explain the lateral motion by noise instead of by the model, and the
    // weakly identified slip level l absorbs the misfit (docs/5, appendix B.7.4:
    // a state-estimation size of 0.02 m^2/s^3 here biases all three
    // stiffnesses by about -30 %). The defaults suit a flat test track; raise
    // disturbanceDensity on public roads where bank changes along the route.
    double disturbanceDensity{1.0e-4};      // lateral field random walk [(m/s^2)^2/s]
    double lateralVelocityDensity{1.0e-4};  // [m^2/s^3]
    double yawRateDensity{1.0e-6};          // [rad^2/s^3]
    double semitrailerYawRateDensity{1.0e-6};   // [rad^2/s^3]

    // Initial uncertainty of a segment.
    double initialLateralVelocityStd{0.3};
    double initialYawRateStd{0.02};
    double initialArticulationStd{0.05};
    double initialDisturbanceStd{0.3};
    // Offsets: steering, gyro bias, accelerometer bias, lidar offset.
    Vector<4> initialOffsets{};
    double steeringOffsetStd{0.5 * 0.017453292519943295};
    double yawRateBiasStd{0.5 * 0.017453292519943295};
    double accelerationBiasStd{0.2};
    double lidarOffsetStd{3.0 * 0.017453292519943295};
    // Carry the offset estimates from one segment to the next.
    bool shareOffsetsAcrossSegments{true};

    // Records below this speed enter neither the update nor the cost. [m/s]
    double minimumSpeed{3.0};
    // A lidar packet is used only when its scan time arrival - tau lies inside
    // its segment for every tau in [delayLower, delayUpper]; the residual
    // vector then has the same slots for every tau the optimizer tries.
    double delayLower{0.0};
    double delayUpper{0.6};

    [[nodiscard]] std::string validationError() const;
};

struct PredictionErrorEvaluation {
    bool valid{};
    // sum(nu^2 / S + ln S) over all used measurements. (B27)
    double cost{std::numeric_limits<double>::infinity()};
    double sumSquares{};       // sum nu^2 / S
    double logDeterminant{};   // sum ln S
    std::size_t measurements{};
    // Filled when requested, one fixed slot per possible measurement; NaN
    // marks a slot that was not used.
    std::vector<double> innovations;
    std::vector<double> variances;
    // Filled with the residuals: each slot's place in the update order, the
    // sample interval of a lidar packet and the number of lidar packets
    // before a sample's rows (-1 if unused). When a lidar scan instant
    // crosses a sample instant between two evaluations, the packet and that
    // sample's rows swap order and their residuals jump; fisherScoring leaves
    // slots whose tag changed out of that difference (appendix B.3.4).
    std::vector<std::int64_t> slotOrder;
    // Final offset estimates [delta0, b_r, b_a, phi0] of the last segment.
    Vector<4> offsets{};
};

// Called after the measurement updates at each sample with the filtered
// augmented state [v_y1, r1, r2, phi, g_b, delta0, b_r, b_a, phi0].
using SampleObserver = std::function<void(
    std::size_t segment, std::size_t sample, const Vector<9>& state)>;

class PredictionErrorProblem {
public:
    PredictionErrorProblem(
        Parameters vehicle,
        std::vector<IdentificationSegment> segments,
        PredictionErrorConfig config);

    [[nodiscard]] PredictionErrorEvaluation evaluate(
        const StiffnessCoordinates& coordinates,
        double lidarDelay,
        bool keepResiduals = false) const;

    [[nodiscard]] PredictionErrorEvaluation evaluate(
        const StiffnessCoordinates& coordinates,
        double lidarDelay,
        bool keepResiduals,
        const SampleObserver& observer) const;

    [[nodiscard]] const AxleLoads& loads() const noexcept;
    [[nodiscard]] const Parameters& vehicle() const noexcept;
    [[nodiscard]] std::size_t residualSlots() const noexcept;
    [[nodiscard]] const PredictionErrorConfig& config() const noexcept;

private:
    struct PreparedSegment {
        const IdentificationSegment* source{};
        std::vector<LidarPacket> lidar;  // usable packets, ascending arrival
        std::size_t slotOffset{};
    };

    Parameters vehicle_{};
    AxleLoads loads_{};
    PredictionErrorConfig config_{};
    std::vector<IdentificationSegment> segments_;
    std::vector<PreparedSegment> prepared_;
    std::size_t slots_{};
};

// Multi-step prediction-error criterion (docs/5, appendix B.5). From the
// filtered state at each window start the (K27) model, with the offsets and
// the bank field of that state held, predicts the measurements open loop over
// `horizon`; the cost is the weighted sum of squares of those prediction
// errors. The MPC uses the same model over the same horizon. The lidar delay
// is fixed (estimated before by the prediction-error method); a packet is
// compared at the sample nearest to its scan instant.
struct MultiStepConfig {
    double horizon{2.0};       // [s]
    double windowStride{0.5};  // [s]
    double settling{2.0};      // skipped at each segment start [s]
    double outputPeriod{0.1};  // spacing of the yaw-rate and accelerometer errors [s]

    [[nodiscard]] std::string validationError() const;
};

class MultiStepProblem {
public:
    MultiStepProblem(
        Parameters vehicle,
        std::vector<IdentificationSegment> segments,
        PredictionErrorConfig prediction,
        MultiStepConfig config,
        double lidarDelay);

    // Innovations and variances hold the prediction errors and their fixed
    // weights, one slot per compared measurement; cost = sumSquares.
    [[nodiscard]] PredictionErrorEvaluation evaluate(
        const StiffnessCoordinates& coordinates,
        bool keepResiduals = false) const;

    [[nodiscard]] std::size_t windows() const noexcept;
    [[nodiscard]] std::size_t residualSlots() const noexcept;

private:
    struct Window {
        std::size_t segment{};
        std::size_t start{};  // sample index of the filtered initial state
        std::size_t steps{};  // samples in the horizon
        std::size_t every{};  // samples between yaw-rate / accelerometer errors
        std::size_t slot{};   // first residual slot
    };

    PredictionErrorProblem filter_;
    Parameters vehicle_{};
    AxleLoads loads_{};
    std::vector<IdentificationSegment> segments_;
    PredictionErrorConfig prediction_{};
    MultiStepConfig config_{};
    double lidarDelay_{};
    // Per segment and sample, the lidar packets whose scan instant is nearest.
    std::vector<std::vector<std::vector<std::size_t>>> lidarAt_;
    std::vector<Window> windows_;
    std::size_t slots_{};
};

// Damped Fisher scoring on J(theta) = cost(theta) + (theta - m)^T W (theta - m)
// with finite-difference sensitivities of the innovations and their variances
// (B33)-(B36b).
struct ScoringOptions {
    int maximumIterations{25};
    double initialDamping{1.0e-3};
    double costTolerance{1.0e-8};   // relative
    double stepTolerance{1.0e-4};   // in units of `scale`
    // Typical magnitude of each parameter; sets the finite-difference steps.
    std::vector<double> scale;
    std::vector<double> lower;
    std::vector<double> upper;
    double finiteDifferenceStep{1.0e-3};  // relative to scale
};

struct ScoringResult {
    std::vector<double> parameters;
    // (data information + prior information)^-1.
    DenseMatrix covariance;
    // Expected information of the data term alone.
    DenseMatrix dataInformation;
    double cost{};
    int iterations{};
    bool converged{};
    std::size_t evaluations{};
};

using ResidualFunction =
    std::function<PredictionErrorEvaluation(const std::vector<double>&)>;

[[nodiscard]] ScoringResult fisherScoring(
    const ResidualFunction& function,
    std::vector<double> start,
    const std::vector<double>& priorMean,
    const DenseMatrix& priorInformation,
    const ScoringOptions& options);

// High-accuracy offline calibration pipeline (docs/5, appendix B): prior A,
// regression B, optional swarm C, scoring D, multi-step refinement E. The
// default calibration is calibrateCorneringStiffnessDirect
// (stiffness_direct_calibration.hpp).
struct CalibrationConfig {
    StiffnessPriorConfig prior{};
    GradientRegressionConfig gradient{};
    PredictionErrorConfig prediction{};
    // Fit a_meas = bias + scale U r1 on quasi-steady records first. Only on a
    // flat track: bank would be read as a scale error.
    bool calibrateAccelerometer{true};
    bool runSwarm{true};
    SwarmOptions swarm{};
    // Segments used by the swarm; empty means all of them.
    std::vector<std::size_t> swarmSegments{};
    // Swarm box half-width in prior standard deviations.
    double swarmPriorWidth{3.0};
    ScoringOptions scoring{};
    bool estimateLidarDelay{true};
    double lidarDelay{0.25};          // nominal value and prior mean [s]
    double lidarDelayPriorStd{0.1};   // [s]

    // Prior of (K1, K2) in scheme D. false: the tyre prior of scheme A. true:
    // the steady-state gradients of scheme B with standard deviation
    // max(steadyStatePriorInflation * sigma_B, steadyStatePriorFloor), the
    // slip level keeping the prior of scheme A.
    bool steadyStatePrior{false};
    double steadyStatePriorInflation{3.0};
    double steadyStatePriorFloor{0.01 * 0.017453292519943295};  // [rad*s^2/m]

    // Stage E: refine (K1, K2, l) with the multi-step prediction-error
    // criterion at the delay estimated by stage D.
    bool multiStepRefinement{true};
    MultiStepConfig multiStep{};

    [[nodiscard]] std::string validationError() const;
};

struct CalibrationResult {
    StiffnessPrior prior{};
    GradientEstimate gradients{};
    bool accelerometerCalibrated{};
    double accelerometerScale{1.0};
    double accelerometerBias{};

    // Starting point: (K1, K2) of scheme B where valid, l of the prior.
    StiffnessCoordinates start{};
    StiffnessCoordinates swarmBest{};
    double swarmLidarDelay{};
    double swarmCost{std::numeric_limits<double>::infinity()};
    std::size_t swarmEvaluations{};
    std::vector<double> swarmHistory;  // best cost after each swarm iteration

    // Final estimate: stage E when applied, otherwise stage D. With stage E
    // the covariance is that of stage D plus d d^T, d the E - D difference, so
    // that the spread between the two criteria shows up as uncertainty.
    StiffnessCoordinates coordinates{};
    Matrix<3, 3> coordinateCovariance{};
    CorneringStiffness stiffness{};
    Matrix<3, 3> stiffnessCovariance{};
    // Stage D alone.
    StiffnessCoordinates predictionErrorCoordinates{};
    Matrix<3, 3> predictionErrorCovariance{};
    bool multiStepApplied{};
    int multiStepIterations{};
    double lidarDelay{};
    double lidarDelayStd{};
    Vector<4> offsets{};
    double cost{};
    int iterations{};
    bool converged{};
    std::size_t evaluations{};
    // Data information in scaled coordinates (theta_i / scale_i), ascending;
    // the first eigenvector is the least identifiable direction.
    std::vector<double> informationEigenvalues;
    DenseMatrix informationEigenvectors;
    std::vector<double> informationScale;
};

[[nodiscard]] CalibrationResult calibrateCorneringStiffness(
    const Parameters& vehicle,
    const std::vector<IdentificationSegment>& segments,
    const CalibrationConfig& config = {});

}  // namespace truck_model
