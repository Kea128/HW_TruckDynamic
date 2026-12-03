#include "truck_model/online_stiffness_identifier.hpp"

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

std::string OnlineIdentifierConfig::validationError() const {
    std::ostringstream errors;
    errors << gradient.validationError() << prediction.validationError()
           << prior.validationError();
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
        errors << "lidarDelay must lie in [delayLower, delayUpper]; ";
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

OnlineStiffnessIdentifier::OnlineStiffnessIdentifier(
    const Parameters& vehicle,
    VehicleConfiguration configuration,
    OnlineIdentifierConfig config,
    const OnlineIdentifierMemory& memory)
    : config_(std::move(config)), memory_(memory), nominal_(vehicle), vehicle_(vehicle),
      configuration_(configuration) {
    const auto error = config_.validationError();
    if (!error.empty()) {
        throw std::invalid_argument(error);
    }
    if (!(nominal_.iz1 > 0.0) || !(nominal_.iz2 > 0.0)) {
        throw std::invalid_argument("vehicle inertias must be > 0");
    }
    // Both configurations must be representable: the nominal semitrailer
    // defines the coupled one.
    (void)staticAxleLoads(nominal_);
    loads_ = loadsOf(vehicle_);
    const auto prior = coupled() ? buildStiffnessPrior(vehicle_, config_.prior)
                                 : buildTractorOnlyPrior(vehicle_, config_.prior);
    auto gradient = config_.gradient;
    gradient.lidarDelay = config_.lidarDelay;
    regression_.configure(withStiffness(vehicle_, prior.stiffness), gradient);
    const auto& remembered = entry(configuration_);
    if (remembered.valid) {
        startFrom(remembered, coupled());
    } else {
        start(prior.coordinates,
              {prior.coordinateCovariance[0][0], prior.coordinateCovariance[1][1],
               prior.coordinateCovariance[2][2]});
    }
    status_.lastEvaluationTime = -1.0e300;
}

StiffnessMemoryEntry& OnlineStiffnessIdentifier::entry(VehicleConfiguration configuration) {
    return configuration == VehicleConfiguration::tractorOnly ? memory_.tractorOnly
                                                              : memory_.semitrailer;
}

StiffnessMemoryEntry OnlineStiffnessIdentifier::current() const {
    StiffnessMemoryEntry entry;
    entry.valid = true;
    entry.loads = loads_;
    entry.slip = {fused_.understeerGradient + fused_.slipLevel, fused_.slipLevel,
                  fused_.slipLevel - fused_.articulationGradient};
    entry.variance = {fusedVariance_[0] + fusedVariance_[2], fusedVariance_[2],
                      fusedVariance_[1] + fusedVariance_[2]};
    if (!coupled()) {
        entry.slip[2] = 0.0;
        entry.variance[2] = 0.0;
    }
    return entry;
}

OnlineIdentifierMemory OnlineStiffnessIdentifier::memory() const {
    OnlineIdentifierMemory memory = memory_;
    (coupled() ? memory.semitrailer : memory.tractorOnly) = current();
    return memory;
}

void OnlineStiffnessIdentifier::startFrom(
    const StiffnessMemoryEntry& source,
    bool sourceHasSemitrailer) {
    const auto before = priorSlipPerLateralAcceleration(source.loads, config_.prior);
    const auto after = priorSlipPerLateralAcceleration(loads_, config_.prior);
    const double s = config_.configurationChangeRelativeStd;
    const auto carry = [&](std::size_t axle, double& slip, double& variance) {
        const double ratio = after[axle] / before[axle];
        slip = source.slip[axle] * ratio;
        variance = source.variance[axle] * ratio * ratio + s * s * slip * slip;
    };
    double front = 0.0;
    double frontVariance = 0.0;
    double rear = 0.0;
    double rearVariance = 0.0;
    carry(0, front, frontVariance);
    carry(1, rear, rearVariance);
    StiffnessCoordinates coordinates{front - rear, 0.0, rear};
    Vector<3> variance{frontVariance + rearVariance, 0.0, rearVariance};
    if (coupled()) {
        double semitrailer = 0.0;
        double semitrailerVariance = 0.0;
        if (config_.rememberSemitrailer && sourceHasSemitrailer) {
            carry(2, semitrailer, semitrailerVariance);
        } else {
            // A coupled semitrailer may be another one: it starts from the prior.
            const auto prior = buildStiffnessPrior(vehicle_, config_.prior);
            semitrailer = loads_.semitrailer / (kStiffnessGravity * prior.stiffness.semitrailer);
            semitrailerVariance = std::pow(config_.prior.relativeStd * semitrailer, 2);
        }
        coordinates.articulationGradient = rear - semitrailer;
        variance[1] = rearVariance + semitrailerVariance;
    }
    start(coordinates, variance);
}

bool OnlineStiffnessIdentifier::coupled() const noexcept {
    return configuration_ == VehicleConfiguration::semitrailer;
}

AxleLoads OnlineStiffnessIdentifier::loadsOf(const Parameters& vehicle) const {
    return coupled() ? staticAxleLoads(vehicle) : tractorOnlyAxleLoads(vehicle);
}

Parameters OnlineStiffnessIdentifier::withSemitrailerMass(double totalMass) const {
    Parameters vehicle = nominal_;
    vehicle.m2 = std::clamp(totalMass - nominal_.m1, config_.minimumSemitrailerMass,
                            config_.maximumSemitrailerMass);
    vehicle.iz2 = nominal_.iz2 * vehicle.m2 / nominal_.m2;
    return vehicle;
}

bool OnlineStiffnessIdentifier::admissible(const StiffnessCoordinates& c) const {
    if (coupled()) {
        return coordinatesAdmissible(c);
    }
    const double front = c.understeerGradient + c.slipLevel;
    return front > 0.0 && c.slipLevel > 0.0 && std::isfinite(front) &&
           std::isfinite(c.slipLevel);
}

CorneringStiffness OnlineStiffnessIdentifier::stiffnessAt(const StiffnessCoordinates& c) const {
    if (coupled()) {
        return stiffnessFromCoordinates(loads_, c);
    }
    CorneringStiffness stiffness;
    stiffness.tractorFront =
        loads_.tractorFront / (kStiffnessGravity * (c.understeerGradient + c.slipLevel));
    stiffness.tractorRear = loads_.tractorRear / (kStiffnessGravity * c.slipLevel);
    return stiffness;
}

StiffnessCoordinates OnlineStiffnessIdentifier::coordinatesOf(
    const CorneringStiffness& stiffness) const {
    if (coupled()) {
        return coordinatesFromStiffness(loads_, stiffness);
    }
    const double front = loads_.tractorFront / (kStiffnessGravity * stiffness.tractorFront);
    const double rear = loads_.tractorRear / (kStiffnessGravity * stiffness.tractorRear);
    return {front - rear, 0.0, rear};
}

void OnlineStiffnessIdentifier::updateWheelbases(const CorneringStiffness& stiffness) {
    const auto vehicle = withStiffness(vehicle_, stiffness);
    if (coupled()) {
        regression_.updateWheelbases(vehicle);
    } else {
        regression_.setWheelbases(tractorOnlyEquivalentWheelbase(vehicle), 0.0);
    }
}

void OnlineStiffnessIdentifier::start(
    const StiffnessCoordinates& coordinates,
    const Vector<3>& variance) {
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

void OnlineStiffnessIdentifier::setConfiguration(VehicleConfiguration configuration) {
    if (configuration == configuration_) {
        return;
    }
    // Remember the latest fused estimate of the configuration being left.
    const auto leaving = current();
    entry(configuration_) = leaving;
    configuration_ = configuration;
    // The mass estimate before coupling describes the tractor alone; the
    // nominal semitrailer stands until the next estimate.
    vehicle_ = nominal_;
    loads_ = loadsOf(vehicle_);
    // The tractor starts from its last estimate in this configuration, else
    // from the one just left.
    const auto& remembered = entry(configuration_);
    if (remembered.valid) {
        startFrom(remembered, coupled());
    } else {
        startFrom(leaving, false);
    }
    ++status_.configurationChanges;
}

void OnlineStiffnessIdentifier::setTotalMass(double totalMass) {
    if (!(totalMass > 0.0) || !std::isfinite(totalMass)) {
        throw std::invalid_argument("total mass must be finite and > 0");
    }
    if (!coupled()) {
        return;
    }
    const auto vehicle = withSemitrailerMass(totalMass);
    const auto newLoads = staticAxleLoads(vehicle);
    const auto relative = [](double a, double b) { return std::abs(a - b) / b; };
    const double change = std::max(
        {relative(newLoads.tractorFront, loads_.tractorFront),
         relative(newLoads.tractorRear, loads_.tractorRear),
         relative(newLoads.semitrailer, loads_.semitrailer)});
    if (change < config_.loadChangeThreshold) {
        return;
    }
    // (S40): scale each D_i by the prior's prediction of its load change.
    const auto slipBefore = priorSlipPerLateralAcceleration(loads_, config_.prior);
    const auto slipAfter = priorSlipPerLateralAcceleration(newLoads, config_.prior);
    const auto transfer = [&](const StiffnessCoordinates& c) {
        const double front = (c.understeerGradient + c.slipLevel) * slipAfter[0] / slipBefore[0];
        const double rear = c.slipLevel * slipAfter[1] / slipBefore[1];
        const double semitrailer =
            (c.slipLevel - c.articulationGradient) * slipAfter[2] / slipBefore[2];
        return StiffnessCoordinates{front - rear, rear - semitrailer, rear};
    };
    status_.coordinates = transfer(status_.coordinates);
    anchor_ = transfer(anchor_);
    fused_ = transfer(fused_);
    // The transfer itself is uncertain: add loadChangeRelativeStd to each
    // D_i, propagated to (K1, K2, l) with T of (S12).
    const double s = config_.loadChangeRelativeStd;
    const double vFront = std::pow(s * (anchor_.understeerGradient + anchor_.slipLevel), 2);
    const double vRear = std::pow(s * anchor_.slipLevel, 2);
    const double vSemitrailer =
        std::pow(s * (anchor_.slipLevel - anchor_.articulationGradient), 2);
    anchorVariance_[0] += vFront + vRear;
    anchorVariance_[1] += vRear + vSemitrailer;
    anchorVariance_[2] += vRear;
    status_.slipLevelVariance += vRear;
    fusedVariance_[0] += vFront + vRear;
    fusedVariance_[1] += vRear + vSemitrailer;
    fusedVariance_[2] += vRear;
    regression_.reset();
    vehicle_ = vehicle;
    loads_ = newLoads;
    status_.semitrailerMass = vehicle_.m2;
    updateWheelbases(stiffnessFromCoordinates(loads_, status_.coordinates));
    restart_ = true;
    ++status_.payloadChanges;
}

void OnlineStiffnessIdentifier::addSample(const LateralSample& sample) {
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

void OnlineStiffnessIdentifier::addLidar(const LidarPacket& packet) {
    if (!coupled()) {
        return;
    }
    regression_.addLidar(packet);
    if (config_.windowEnabled) {
        lidar_.push_back(packet);
    }
}

bool OnlineStiffnessIdentifier::tryWindow(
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
        if (coupled()) {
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
        } else {
            const TractorPredictionErrorProblem problem(vehicle_, {window}, config_.prediction);
            const std::vector<double> mean2{candidate.understeerGradient, candidate.slipLevel};
            DenseMatrix information(2, 2);
            information(0, 0) = 1.0 / variance[0];
            information(1, 1) = 1.0 / variance[2];
            auto scoring = config_.scoring;
            if (scoring.scale.empty()) {
                scoring.scale = {std::sqrt(variance[0]), std::sqrt(variance[2])};
            }
            const ResidualFunction residuals = [&](const std::vector<double>& t) {
                return problem.evaluate({t[0], 0.0, t[1]}, true);
            };
            const auto solved = fisherScoring(residuals, mean2, mean2, information, scoring);
            const double posterior = solved.covariance(1, 1);
            if (!solved.converged ||
                !(std::sqrt(posterior) < config_.windowInformationGain * std::sqrt(variance[2]))) {
                return false;
            }
            const StiffnessCoordinates solution{solved.parameters[0], 0.0, solved.parameters[1]};
            if (!admissible(solution)) {
                return false;
            }
            candidate = solution;
            variance[0] = solved.covariance(0, 0);
            variance[2] = solved.covariance(1, 1);
        }
        ++status_.windowAccepted;
        return true;
    } catch (const std::exception&) {
        // A window that the filter cannot process is skipped, never fatal.
        return false;
    }
}

std::optional<OnlineIdentifierUpdate> OnlineStiffnessIdentifier::poll(double time) {
    if (time - status_.lastEvaluationTime < config_.publishPeriod && !restart_) {
        return std::nullopt;
    }
    status_.lastEvaluationTime = time;
    status_.gradients = regression_.estimate();

    // (S39): start values as prior, forgetting regression as the measurement.
    StiffnessCoordinates candidate = anchor_;
    candidate.slipLevel = status_.coordinates.slipLevel;
    Vector<3> variance{anchorVariance_[0], anchorVariance_[1], status_.slipLevelVariance};
    const double floor = config_.regressionStdFloor * config_.regressionStdFloor;
    bool steadyStateUsed = false;
    if (status_.gradients.steering.valid) {
        fuse(candidate.understeerGradient, variance[0],
             status_.gradients.steering.gradient,
             std::max(status_.gradients.steering.covariance[1][1], floor));
        steadyStateUsed = true;
    }
    if (coupled() && status_.gradients.articulation.valid) {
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
    if (!admissible(candidate)) {
        return std::nullopt;
    }
    fused_ = candidate;
    fusedVariance_ = variance;

    // Rate limit against the published value and bound against the start
    // values at the current loads, axle by axle.
    const auto target = stiffnessAt(candidate);
    const auto reference = stiffnessAt(anchor_);
    const auto published = restart_ ? reference : status_.stiffness;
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
    if (coupled()) {
        next.semitrailer =
            limit(target.semitrailer, published.semitrailer, reference.semitrailer);
    }

    const auto relative = [](double a, double b) { return std::abs(a - b) / b; };
    double change = std::max(relative(next.tractorFront, status_.stiffness.tractorFront),
                             relative(next.tractorRear, status_.stiffness.tractorRear));
    if (coupled()) {
        change = std::max(change, relative(next.semitrailer, status_.stiffness.semitrailer));
    }
    if (!restart_ && change < config_.minimumRelativeChange) {
        return std::nullopt;
    }
    OnlineIdentifierUpdate update;
    update.time = time;
    update.configuration = configuration_;
    update.stiffness = next;
    update.coordinates = coordinatesOf(next);
    update.steadyStateUsed = steadyStateUsed;
    update.windowUsed = windowUsed;
    update.restarted = restart_;
    status_.stiffness = next;
    status_.coordinates = update.coordinates;
    updateWheelbases(next);
    ++status_.publications;
    restart_ = false;
    return update;
}

const OnlineIdentifierStatus& OnlineStiffnessIdentifier::status() const noexcept {
    return status_;
}

Parameters OnlineStiffnessIdentifier::parameters() const {
    auto vehicle = withStiffness(vehicle_, status_.stiffness);
    if (!coupled()) {
        vehicle.m2 = 0.0;
        vehicle.iz2 = 0.0;
        vehicle.c2r = 0.0;
    }
    return vehicle;
}

}  // namespace truck_model
