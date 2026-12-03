#include "truck_model/online_stiffness_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace truck_model {
namespace {

// Precision-weighted fusion of two independent Gaussian estimates. (S39)
void fuse(double& mean, double& variance, double other, double otherVariance) {
    const double weight = variance / (variance + otherVariance);
    mean += weight * (other - mean);
    variance = variance * otherVariance / (variance + otherVariance);
}

}  // namespace

std::string OnlineAdapterConfig::validationError() const {
    std::ostringstream errors;
    errors << gradient.validationError() << prediction.validationError();
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and > 0; ";
        }
    };
    positive(understeerGradientStdFloor, "understeerGradientStdFloor");
    positive(articulationGradientStdFloor, "articulationGradientStdFloor");
    positive(regressionStdFloor, "regressionStdFloor");
    positive(publishPeriod, "publishPeriod");
    if (!(minimumRelativeChange >= 0.0)) {
        errors << "minimumRelativeChange must be >= 0; ";
    }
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
        errors << "lidarDelay must lie in [delayLower, delayUpper]; ";
    }
    errors << loadTransferPrior.validationError();
    if (!(loadChangeRelativeStd >= 0.0) || !std::isfinite(loadChangeRelativeStd)) {
        errors << "loadChangeRelativeStd must be finite and >= 0; ";
    }
    if (!(loadChangeThreshold >= 0.0) || !std::isfinite(loadChangeThreshold)) {
        errors << "loadChangeThreshold must be finite and >= 0; ";
    }
    return errors.str();
}

OnlineCorneringStiffnessAdapter::OnlineCorneringStiffnessAdapter(
    const Parameters& vehicle,
    const StiffnessCoordinates& calibrated,
    const Matrix<3, 3>& calibratedCovariance,
    OnlineAdapterConfig config)
    : config_(std::move(config)), vehicle_(vehicle), calibrated_(calibrated) {
    const auto error = config_.validationError();
    if (!error.empty()) {
        throw std::invalid_argument(error);
    }
    if (!coordinatesAdmissible(calibrated_)) {
        throw std::invalid_argument("calibrated coordinates are not admissible");
    }
    for (std::size_t i = 0; i < 3; ++i) {
        if (!(calibratedCovariance[i][i] > 0.0)) {
            throw std::invalid_argument("calibrated variances must be > 0");
        }
    }
    calibratedVariance_ = {
        std::max(calibratedCovariance[0][0],
                 config_.understeerGradientStdFloor * config_.understeerGradientStdFloor),
        std::max(calibratedCovariance[1][1],
                 config_.articulationGradientStdFloor * config_.articulationGradientStdFloor),
        calibratedCovariance[2][2]};
    auto gradient = config_.gradient;
    gradient.lidarDelay = config_.lidarDelay;
    loads_ = staticAxleLoads(vehicle_);
    status_.coordinates = calibrated_;
    status_.stiffness = stiffnessFromCoordinates(loads_, calibrated_);
    regression_.configure(withStiffness(vehicle_, status_.stiffness), gradient);
    status_.slipLevelVariance = calibratedVariance_[2];
    status_.lastEvaluationTime = -1.0e300;
}

void OnlineCorneringStiffnessAdapter::setVehicle(const Parameters& vehicle) {
    const auto newLoads = staticAxleLoads(vehicle);
    const auto relative = [](double a, double b) { return std::abs(a - b) / b; };
    const double change = std::max(
        {relative(newLoads.tractorFront, loads_.tractorFront),
         relative(newLoads.tractorRear, loads_.tractorRear),
         relative(newLoads.semitrailer, loads_.semitrailer)});
    if (change >= config_.loadChangeThreshold) {
        // (S40): scale each D_i by the prior's prediction of its load change.
        const auto before = buildStiffnessPrior(vehicle_, config_.loadTransferPrior);
        const auto after = buildStiffnessPrior(vehicle, config_.loadTransferPrior);
        const auto slipBefore = slipPerLateralAcceleration(before.loads, before.stiffness);
        const auto slipAfter = slipPerLateralAcceleration(after.loads, after.stiffness);
        const auto transfer = [&](const StiffnessCoordinates& c) {
            const double front = (c.understeerGradient + c.slipLevel) * slipAfter[0] / slipBefore[0];
            const double rear = c.slipLevel * slipAfter[1] / slipBefore[1];
            const double semitrailer =
                (c.slipLevel - c.articulationGradient) * slipAfter[2] / slipBefore[2];
            return StiffnessCoordinates{front - rear, rear - semitrailer, rear};
        };
        status_.coordinates = transfer(status_.coordinates);
        calibrated_ = transfer(calibrated_);
        // The transfer itself is uncertain: add loadChangeRelativeStd to each
        // D_i, propagated to (K1, K2, l) with T of (S12).
        const double s = config_.loadChangeRelativeStd;
        const double vFront = std::pow(s * (calibrated_.understeerGradient + calibrated_.slipLevel), 2);
        const double vRear = std::pow(s * calibrated_.slipLevel, 2);
        const double vSemitrailer =
            std::pow(s * (calibrated_.slipLevel - calibrated_.articulationGradient), 2);
        calibratedVariance_[0] += vFront + vRear;
        calibratedVariance_[1] += vRear + vSemitrailer;
        calibratedVariance_[2] += vRear;
        status_.slipLevelVariance += vRear;
        regression_.reset();
    }
    loads_ = newLoads;
    vehicle_ = vehicle;
    regression_.updateWheelbases(
        withStiffness(vehicle_, stiffnessFromCoordinates(loads_, status_.coordinates)));
    loadChanged_ = true;
}

void OnlineCorneringStiffnessAdapter::addSample(const LateralSample& sample) {
    regression_.addSample(sample);
    if (config_.windowEnabled) {
        samples_.push_back(sample);
        while (!samples_.empty() &&
               samples_.front().time < sample.time - config_.windowLength - 1.0) {
            samples_.pop_front();
        }
        while (!lidar_.empty() &&
               lidar_.front().arrivalTime < sample.time - config_.windowLength - 1.0) {
            lidar_.pop_front();
        }
    }
}

void OnlineCorneringStiffnessAdapter::addLidar(const LidarPacket& packet) {
    regression_.addLidar(packet);
    if (config_.windowEnabled) {
        lidar_.push_back(packet);
    }
}

bool OnlineCorneringStiffnessAdapter::tryWindow(
    double time,
    StiffnessCoordinates& candidate,
    Vector<3>& variance) {
    if (time - lastWindowTime_ < config_.windowPeriod) {
        return false;
    }
    IdentificationSegment window;
    window.label = "online window";
    for (const auto& s : samples_) {
        if (s.time >= time - config_.windowLength && s.time <= time) {
            window.samples.push_back(s);
        }
    }
    if (window.samples.size() < 40 ||
        window.samples.back().time - window.samples.front().time <
            0.8 * config_.windowLength) {
        return false;
    }
    double mean = 0.0;
    for (const auto& s : window.samples) {
        mean += s.lateralAcceleration;
    }
    mean /= static_cast<double>(window.samples.size());
    double spread = 0.0;
    for (const auto& s : window.samples) {
        spread += (s.lateralAcceleration - mean) * (s.lateralAcceleration - mean);
    }
    spread = std::sqrt(spread / static_cast<double>(window.samples.size()));
    if (spread < config_.windowMinimumAccelerationStd) {
        return false;
    }
    for (const auto& packet : lidar_) {
        window.lidar.push_back(packet);
    }
    lastWindowTime_ = time;
    ++status_.windowSolves;

    try {
        const PredictionErrorProblem problem(vehicle_, {window}, config_.prediction);
        const std::vector<double> mean3{
            candidate.understeerGradient, candidate.articulationGradient,
            candidate.slipLevel};
        DenseMatrix information(3, 3);
        for (std::size_t i = 0; i < 3; ++i) {
            information(i, i) = 1.0 / variance[i];
        }
        auto scoring = config_.scoring;
        if (scoring.scale.empty()) {
            scoring.scale = {std::sqrt(variance[0]), std::sqrt(variance[1]),
                             std::sqrt(variance[2])};
        }
        const double delay = config_.lidarDelay;
        const ResidualFunction residuals = [&](const std::vector<double>& t) {
            return problem.evaluate({t[0], t[1], t[2]}, delay, true);
        };
        const auto solved = fisherScoring(residuals, mean3, mean3, information, scoring);
        const double posterior = solved.covariance(2, 2);
        if (!solved.converged ||
            !(std::sqrt(posterior) < config_.windowInformationGain * std::sqrt(variance[2]))) {
            return false;
        }
        const StiffnessCoordinates solution{
            solved.parameters[0], solved.parameters[1], solved.parameters[2]};
        if (!coordinatesAdmissible(solution)) {
            return false;
        }
        candidate = solution;
        for (std::size_t i = 0; i < 3; ++i) {
            variance[i] = solved.covariance(i, i);
        }
        ++status_.windowAccepted;
        return true;
    } catch (const std::exception&) {
        // A window that the filter cannot process is skipped, never fatal.
        return false;
    }
}

std::optional<StiffnessUpdate> OnlineCorneringStiffnessAdapter::poll(double time) {
    if (time - status_.lastEvaluationTime < config_.publishPeriod && !loadChanged_) {
        return std::nullopt;
    }
    status_.lastEvaluationTime = time;
    status_.gradients = regression_.estimate();

    // (S39): calibration as prior, forgetting regression as the measurement.
    StiffnessCoordinates candidate = calibrated_;
    candidate.slipLevel = status_.coordinates.slipLevel;
    Vector<3> variance{calibratedVariance_[0], calibratedVariance_[1],
                       status_.slipLevelVariance};
    const double floor = config_.regressionStdFloor * config_.regressionStdFloor;
    bool steadyStateUsed = false;
    if (status_.gradients.steering.valid) {
        fuse(candidate.understeerGradient, variance[0],
             status_.gradients.steering.gradient,
             std::max(status_.gradients.steering.covariance[1][1], floor));
        steadyStateUsed = true;
    }
    if (status_.gradients.articulation.valid) {
        fuse(candidate.articulationGradient, variance[1],
             status_.gradients.articulation.gradient,
             std::max(status_.gradients.articulation.covariance[1][1], floor));
        steadyStateUsed = true;
    }
    bool windowUsed = false;
    if (config_.windowEnabled) {
        windowUsed = tryWindow(time, candidate, variance);
        if (windowUsed) {
            status_.slipLevelVariance = variance[2];
        }
    }
    if (!coordinatesAdmissible(candidate)) {
        return std::nullopt;
    }

    // Rate limit against the published value and bound against the
    // calibration at the current loads, axle by axle.
    const auto target = stiffnessFromCoordinates(loads_, candidate);
    const auto reference = stiffnessFromCoordinates(loads_, calibrated_);
    const auto published = loadChanged_ ? reference : status_.stiffness;
    const auto limit = [&](double wanted, double current, double anchor) {
        const double stepped = std::clamp(
            wanted, current * (1.0 - config_.maximumRelativeStep),
            current * (1.0 + config_.maximumRelativeStep));
        return std::clamp(
            stepped, anchor * (1.0 - config_.maximumRelativeDeviation),
            anchor * (1.0 + config_.maximumRelativeDeviation));
    };
    CorneringStiffness next;
    next.tractorFront = limit(target.tractorFront, published.tractorFront, reference.tractorFront);
    next.tractorRear = limit(target.tractorRear, published.tractorRear, reference.tractorRear);
    next.semitrailer = limit(target.semitrailer, published.semitrailer, reference.semitrailer);

    const auto relative = [](double a, double b) { return std::abs(a - b) / b; };
    const double change = std::max(
        {relative(next.tractorFront, status_.stiffness.tractorFront),
         relative(next.tractorRear, status_.stiffness.tractorRear),
         relative(next.semitrailer, status_.stiffness.semitrailer)});
    if (!loadChanged_ && change < config_.minimumRelativeChange) {
        return std::nullopt;
    }
    StiffnessUpdate update;
    update.time = time;
    update.stiffness = next;
    update.coordinates = coordinatesFromStiffness(loads_, next);
    update.steadyStateUsed = steadyStateUsed;
    update.windowUsed = windowUsed;
    update.loadChanged = loadChanged_;
    status_.stiffness = next;
    status_.coordinates = update.coordinates;
    regression_.updateWheelbases(withStiffness(vehicle_, next));
    ++status_.publications;
    loadChanged_ = false;
    return update;
}

const OnlineAdapterStatus& OnlineCorneringStiffnessAdapter::status() const noexcept {
    return status_;
}

Parameters OnlineCorneringStiffnessAdapter::parameters() const {
    return withStiffness(vehicle_, status_.stiffness);
}

}  // namespace truck_model
