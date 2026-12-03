#pragma once

#include "sensor_model.hpp"

#include "truck_model/steady_state_gradient.hpp"
#include "truck_model/stiffness_direct_calibration.hpp"
#include "truck_model/stiffness_identification.hpp"
#include "truck_model/stiffness_model.hpp"

#include <cstddef>
#include <limits>
#include <map>
#include <string>
#include <vector>

// Candidate estimation schemes of docs/5, appendix C, run on identical data by
// truck_stiffness_schemes. Only the scheme finally recommended lives in the
// library; the others are reference implementations for the comparison.
namespace stiffness_study::schemes {

using Vec4 = truck_model::Vector<4>;
using Mat4 = truck_model::Matrix<4, 4>;
using Vec9 = truck_model::Vector<9>;
using Mat9 = truck_model::Matrix<9, 9>;

// Data and the preprocessing every scheme shares: standstill gyro bias, the
// tyre prior, the accelerometer calibration and steady-state gradients of the
// regression, and the PEM settings built from the sensor specification.
struct Context {
    truck_model::Parameters vehicle{};  // geometry, masses, group radii
    truck_model::AxleLoads loads{};
    std::vector<truck_model::IdentificationSegment> segments;
    std::vector<double> segmentSpeed;    // mean speed per segment [m/s]
    std::vector<std::string> segmentKind;  // manoeuvre name per segment
    SensorConfig sensors{};               // noise specification
    double gyroBias{};
    truck_model::StiffnessPrior prior{};
    truck_model::GradientEstimate gradients{};
    double accelerometerScale{1.0};
    double accelerometerBias{};
    truck_model::StiffnessCoordinates start{};      // (K1, K2) of B, l of A
    truck_model::PredictionErrorConfig prediction{};  // offsets from B
    truck_model::CalibrationConfig calibration{};   // the library pipeline
    double nominalDelay{0.25};  // used by schemes that cannot estimate it [s]
};

[[nodiscard]] Context makeContext(
    const truck_model::Parameters& vehicle,
    const std::vector<truck_model::IdentificationSegment>& segments,
    const std::vector<double>& segmentSpeed,
    const std::vector<std::string>& segmentKind,
    const SensorConfig& sensors,
    double gyroBias);

struct SchemeResult {
    std::string id;
    std::string name;
    bool valid{};
    truck_model::StiffnessCoordinates coordinates{};
    truck_model::CorneringStiffness stiffness{};
    double lidarDelay{std::numeric_limits<double>::quiet_NaN()};
    double seconds{};
    std::size_t evaluations{};
    std::string note;
};

[[nodiscard]] SchemeResult finish(
    const Context& context,
    std::string id,
    std::string name,
    const truck_model::StiffnessCoordinates& coordinates);

// ---- Kalman filter of the augmented (K27) model on the sample grid: the
// filter of the prediction-error method with each lidar packet applied at
// the sample nearest to its scan instant.
struct GridModel {
    truck_model::Matrix<4, 4> a{};  // continuous (K27)
    truck_model::Vector<4> b{};
    Mat9 transition{};
    Vec4 inputGain{};
    Vec4 slopeGain{};
    Mat9 noise{};
};

[[nodiscard]] GridModel gridModel(
    const truck_model::Parameters& model,
    double speed,
    double dt,
    const truck_model::Vector<5>& density);

struct GridStep {
    const GridModel* model{};  // interval k -> k+1
    double input{};             // measured steering at k
    double slope{};             // its slope over the interval
};

struct GridRun {
    std::vector<Vec9> prior;       // per sample, before its updates
    std::vector<Vec9> posterior;   // per sample, after its updates
    std::vector<Mat9> priorCovariance;
    std::vector<Mat9> posteriorCovariance;
    std::vector<GridStep> steps;    // size n - 1
    std::vector<std::vector<std::size_t>> lidarAt;  // packet indices per sample
    double cost{};
    std::size_t measurements{};
};

class GridFilter {
public:
    GridFilter(const truck_model::Parameters& vehicle,
               truck_model::PredictionErrorConfig config,
               double lidarDelay);

    // False when the coordinates imply a non-positive stiffness.
    bool setCoordinates(const truck_model::StiffnessCoordinates& coordinates);
    [[nodiscard]] const truck_model::Parameters& model() const noexcept;
    [[nodiscard]] const truck_model::PredictionErrorConfig& config() const noexcept;
    [[nodiscard]] double lidarDelay() const noexcept;

    // Filters one segment; offsets and their covariance are carried in and out.
    [[nodiscard]] GridRun run(
        const truck_model::IdentificationSegment& segment,
        Vec4& offsets,
        Mat4& offsetCovariance,
        bool keepCovariances) const;

    // Accelerometer row of (B25)-(B26): prediction = row . x + offset.
    void accelerometerRow(const GridModel& model, double speed, double steering,
                          Vec9& row, double& offset) const;

    [[nodiscard]] const GridModel& modelAt(double speed, double dt) const;

private:
    truck_model::Parameters vehicle_{};
    truck_model::AxleLoads loads_{};
    truck_model::Parameters model_{};
    truck_model::PredictionErrorConfig config_{};
    double lidarDelay_{};
    truck_model::Vector<5> density_{};
    mutable std::map<long long, GridModel> cache_;
};

// Rauch-Tung-Striebel smoother over a GridRun with covariances.
[[nodiscard]] std::vector<Vec9> smooth(const GridRun& run);

// ---- Schemes. Each returns its estimate; see docs/5, appendix C.
[[nodiscard]] SchemeResult priorScheme(const Context& context);
[[nodiscard]] SchemeResult regressionScheme(const Context& context);
[[nodiscard]] SchemeResult inverseDynamicsScheme(const Context& context);
[[nodiscard]] SchemeResult frequencyScheme(const Context& context, double maximumFrequency);
// Two results from one swarm: the swarm optimum alone (the plain
// output-error + PSO proposal) and the swarm optimum refined by scoring.
[[nodiscard]] std::vector<SchemeResult> outputErrorSchemes(const Context& context,
                                                           std::size_t iterations);
// The library pipeline: stage D alone, D with the steady-state prior, or the
// recommended D + E (multi-step refinement).
[[nodiscard]] SchemeResult predictionErrorScheme(const Context& context,
                                                 bool steadyStatePrior,
                                                 bool multiStep,
                                                 truck_model::CalibrationResult* full = nullptr);
[[nodiscard]] SchemeResult multiStepScheme(const Context& context, double horizon);
[[nodiscard]] SchemeResult augmentedEkfScheme(const Context& context);
[[nodiscard]] SchemeResult particleScheme(const Context& context, std::size_t particles);
[[nodiscard]] SchemeResult alternatingScheme(const Context& context, int iterations);
[[nodiscard]] SchemeResult mcmcScheme(const Context& context,
                                      const truck_model::CalibrationResult& map,
                                      std::size_t iterations);

// The recommended scheme of the library (direct swarm on the output error),
// with the noise specification of the context.
[[nodiscard]] truck_model::DirectCalibrationConfig directConfig(const Context& context);
[[nodiscard]] SchemeResult directSwarmScheme(const Context& context,
                                             const truck_model::DirectCalibrationConfig& config,
                                             std::string id, std::string name,
                                             truck_model::DirectCalibrationResult* full = nullptr);

}  // namespace stiffness_study::schemes
