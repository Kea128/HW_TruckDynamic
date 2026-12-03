#include "truck_model/periodic_direct_identifier.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace truck_model {

std::string PeriodicDirectConfig::validationError() const {
    std::ostringstream errors;
    errors << direct.validationError() << prior.validationError();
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
    positive(straightSteeringStd, "straightSteeringStd");
    positive(straightYawRateStd, "straightYawRateStd");
    positive(straightAccelerationStd, "straightAccelerationStd");
    positive(straightYawRateLevel, "straightYawRateLevel");
    if (!std::isfinite(yawRateReference)) {
        errors << "yawRateReference must be finite; ";
    }
    positive(minimumSpeed, "minimumSpeed");
    positive(segmentLength, "segmentLength");
    positive(minimumSegmentLength, "minimumSegmentLength");
    if (!(segmentLength > direct.leadIn) || !(minimumSegmentLength > direct.leadIn)) {
        errors << "segments must be longer than the lead-in; ";
    }
    positive(batchPeriod, "batchPeriod");
    if (minimumSegments == 0 || maximumSegments < minimumSegments) {
        errors << "need 0 < minimumSegments <= maximumSegments; ";
    }
    nonNegative(loadChangeThreshold, "loadChangeThreshold");
    nonNegative(payloadResetThreshold, "payloadResetThreshold");
    positive(minimumSemitrailerMass, "minimumSemitrailerMass");
    if (!(maximumSemitrailerMass >= minimumSemitrailerMass) ||
        !std::isfinite(maximumSemitrailerMass)) {
        errors << "maximumSemitrailerMass must be finite and >= minimumSemitrailerMass; ";
    }
    if (!(maximumAccelerometerResidual > 0.0)) {
        errors << "maximumAccelerometerResidual must be > 0 (+infinity disables the gate); ";
    }
    if (!(maximumRelativeStd > 0.0)) {
        errors << "maximumRelativeStd must be > 0 (+infinity disables the gate); ";
    }
    return errors.str();
}

PeriodicDirectIdentifier::PeriodicDirectIdentifier(
    const Parameters& vehicle,
    VehicleConfiguration configuration,
    PeriodicDirectConfig config)
    : config_(std::move(config)), nominal_(vehicle), vehicle_(vehicle),
      configuration_(configuration) {
    const auto error = config_.validationError();
    if (!error.empty()) {
        throw std::invalid_argument(error);
    }
    if (!(nominal_.iz1 > 0.0) || !(nominal_.iz2 > 0.0)) {
        throw std::invalid_argument("vehicle inertias must be > 0");
    }
    (void)staticAxleLoads(nominal_);
    loads_ = loadsOf(vehicle_);
    restart();
}

bool PeriodicDirectIdentifier::coupled() const noexcept {
    return configuration_ == VehicleConfiguration::semitrailer;
}

AxleLoads PeriodicDirectIdentifier::loadsOf(const Parameters& vehicle) const {
    return coupled() ? staticAxleLoads(vehicle) : tractorOnlyAxleLoads(vehicle);
}

bool PeriodicDirectIdentifier::passesGates(const DirectCalibrationResult& result) const {
    // The limits are > 0; +infinity passes everything, NaN fails a finite limit.
    const auto within = [](double value, double limit) {
        return std::isinf(limit) || value <= limit;
    };
    bool passed = !config_.direct.useAccelerometer ||
                  within(result.normalizedResidual[2], config_.maximumAccelerometerResidual);
    for (std::size_t i = 0; i < (coupled() ? 3u : 2u); ++i) {
        passed = passed && within(result.relativeStd[i], config_.maximumRelativeStd);
    }
    return passed;
}

void PeriodicDirectIdentifier::restart() {
    // Start value: the last batch result in this configuration carried to the
    // current loads (S40a), else the tyre-data prior; a coupled semitrailer
    // always from the prior.
    const auto prior = coupled() ? buildStiffnessPrior(vehicle_, config_.prior)
                                 : buildTractorOnlyPrior(vehicle_, config_.prior);
    CorneringStiffness start = prior.stiffness;
    const auto& remembered = remembered_[coupled() ? 1 : 0];
    if (remembered.valid) {
        const auto before = priorSlipPerLateralAcceleration(remembered.loads, config_.prior);
        const auto after = priorSlipPerLateralAcceleration(loads_, config_.prior);
        const double g = kStiffnessGravity;
        const double front = remembered.loads.tractorFront /
                             (g * remembered.stiffness.tractorFront) * after[0] / before[0];
        const double rear = remembered.loads.tractorRear /
                            (g * remembered.stiffness.tractorRear) * after[1] / before[1];
        start.tractorFront = loads_.tractorFront / (g * front);
        start.tractorRear = loads_.tractorRear / (g * rear);
    }
    status_.configuration = configuration_;
    status_.semitrailerMass = coupled() ? vehicle_.m2 : 0.0;
    status_.stiffness = start;
    status_.fromBatch = false;
    segments_.clear();
    current_ = {};
    collecting_ = false;
    status_.storedSegments = 0;
    status_.pendingSeconds = 0.0;
    status_.collectedSegments = 0;
    status_.collectedSeconds = 0.0;
    massApplied_ = false;
    announce_ = true;
}

void PeriodicDirectIdentifier::setConfiguration(VehicleConfiguration configuration) {
    if (configuration == configuration_) {
        return;
    }
    configuration_ = configuration;
    // The mass estimate before coupling describes the tractor alone.
    vehicle_ = nominal_;
    loads_ = loadsOf(vehicle_);
    recent_.clear();
    lidar_.clear();
    restart();
}

void PeriodicDirectIdentifier::setTotalMass(double totalMass) {
    if (!(totalMass > 0.0) || !std::isfinite(totalMass)) {
        throw std::invalid_argument("total mass must be finite and > 0");
    }
    if (!coupled()) {
        return;
    }
    Parameters vehicle = nominal_;
    vehicle.m2 = std::clamp(totalMass - nominal_.m1, config_.minimumSemitrailerMass,
                            config_.maximumSemitrailerMass);
    vehicle.iz2 = nominal_.iz2 * vehicle.m2 / nominal_.m2;
    const auto newLoads = staticAxleLoads(vehicle);
    const auto relative = [](double a, double b) { return std::abs(a - b) / b; };
    const double change = std::max(
        {relative(newLoads.tractorFront, loads_.tractorFront),
         relative(newLoads.tractorRear, loads_.tractorRear),
         relative(newLoads.semitrailer, loads_.semitrailer)});
    if (change < config_.loadChangeThreshold) {
        return;
    }
    // The published value follows the loads (S40) until the next batch.
    const auto before = priorSlipPerLateralAcceleration(loads_, config_.prior);
    const auto after = priorSlipPerLateralAcceleration(newLoads, config_.prior);
    const double g = kStiffnessGravity;
    auto& c = status_.stiffness;
    c.tractorFront = newLoads.tractorFront /
                     (g * loads_.tractorFront / (g * c.tractorFront) * after[0] / before[0]);
    c.tractorRear = newLoads.tractorRear /
                    (g * loads_.tractorRear / (g * c.tractorRear) * after[1] / before[1]);
    c.semitrailer = newLoads.semitrailer /
                    (g * loads_.semitrailer / (g * c.semitrailer) * after[2] / before[2]);
    // A large change after the first estimate of this coupling is a real
    // loading event: the collected segments belong to the old payload.
    if (massApplied_ && relative(vehicle.m2, vehicle_.m2) >= config_.payloadResetThreshold) {
        segments_.clear();
        current_ = {};
        collecting_ = false;
        status_.storedSegments = 0;
        status_.pendingSeconds = 0.0;
    }
    vehicle_ = vehicle;
    loads_ = newLoads;
    status_.semitrailerMass = vehicle_.m2;
    massApplied_ = true;
    announce_ = true;
}

bool PeriodicDirectIdentifier::straightRecently() const {
    if (recent_.empty()) {
        return false;
    }
    const double end = recent_.back().time;
    const double start = end - config_.direct.leadIn;
    if (recent_.front().time > start + 1.0e-9) {
        return false;
    }
    double sum[3] = {0.0, 0.0, 0.0};
    double squares[3] = {0.0, 0.0, 0.0};
    std::size_t count = 0;
    for (const auto& s : recent_) {
        if (s.time < start - 1.0e-9) {
            continue;
        }
        if (!(s.speed >= config_.minimumSpeed)) {
            return false;
        }
        const double v[3] = {s.steering, s.tractorYawRate, s.lateralAcceleration};
        for (std::size_t i = 0; i < 3; ++i) {
            sum[i] += v[i];
            squares[i] += v[i] * v[i];
        }
        ++count;
    }
    if (count < 2) {
        return false;
    }
    const double n = static_cast<double>(count);
    const auto stdOf = [&](std::size_t i) {
        return std::sqrt(std::max(squares[i] / n - (sum[i] / n) * (sum[i] / n), 0.0));
    };
    return stdOf(0) <= config_.straightSteeringStd && stdOf(1) <= config_.straightYawRateStd &&
           stdOf(2) <= config_.straightAccelerationStd &&
           std::abs(sum[1] / n - config_.yawRateReference) <= config_.straightYawRateLevel;
}

void PeriodicDirectIdentifier::closeSegment() {
    collecting_ = false;
    const double t0 = current_.samples.front().time;
    const double t1 = current_.samples.back().time;
    if (t1 - t0 >= config_.minimumSegmentLength) {
        for (const auto& packet : lidar_) {
            if (packet.arrivalTime >= t0 && packet.arrivalTime <= t1) {
                current_.lidar.push_back(packet);
            }
        }
        segments_.push_back(std::move(current_));
        while (segments_.size() > config_.maximumSegments) {
            segments_.pop_front();
        }
        status_.pendingSeconds += t1 - t0;
        ++status_.collectedSegments;
        status_.collectedSeconds += t1 - t0;
    }
    current_ = {};
    status_.storedSegments = segments_.size();
}

void PeriodicDirectIdentifier::addSample(const LateralSample& sample) {
    if (!recent_.empty() && sample.time < recent_.back().time) {
        throw std::invalid_argument("lateral samples must not go back in time");
    }
    recent_.push_back(sample);
    while (recent_.front().time < sample.time - config_.direct.leadIn - 1.0) {
        recent_.pop_front();
    }
    const double keep = sample.time - config_.segmentLength - config_.direct.leadIn - 1.0;
    while (!lidar_.empty() && lidar_.front().arrivalTime < keep) {
        lidar_.pop_front();
    }
    if (collecting_) {
        const auto& last = current_.samples.back();
        const bool continuous = sample.speed >= config_.minimumSpeed &&
                                sample.time > last.time && sample.time - last.time < 0.5;
        if (continuous) {
            current_.samples.push_back(sample);
        }
        if (!continuous ||
            current_.samples.back().time - current_.samples.front().time >= config_.segmentLength) {
            closeSegment();
        }
    }
    if (!collecting_ && straightRecently()) {
        // A segment starts with the lead-in already held in recent_.
        current_ = {};
        current_.label = "online segment";
        const double start = sample.time - config_.direct.leadIn;
        for (const auto& s : recent_) {
            if (s.time >= start - 1.0e-9) {
                current_.samples.push_back(s);
            }
        }
        collecting_ = true;
    }
}

void PeriodicDirectIdentifier::addLidar(const LidarPacket& packet) {
    if (!coupled() || !std::isfinite(packet.arrivalTime) || !std::isfinite(packet.articulation)) {
        return;
    }
    lidar_.push_back(packet);
}

std::optional<PeriodicDirectUpdate> PeriodicDirectIdentifier::poll(double time) {
    if (status_.pendingSeconds >= config_.batchPeriod &&
        segments_.size() >= config_.minimumSegments) {
        const std::vector<IdentificationSegment> data(segments_.begin(), segments_.end());
        const auto clock = std::chrono::steady_clock::now();
        bool solved = false;
        try {
            status_.lastResult = coupled()
                                     ? calibrateCorneringStiffnessDirect(vehicle_, data, config_.direct)
                                     : calibrateTractorStiffnessDirect(vehicle_, data, config_.direct);
            solved = true;
        } catch (const std::exception&) {
            // No admissible stiffness or unusable data: keep the published value.
            ++status_.failedBatches;
        }
        status_.lastBatchComputeSeconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - clock).count();
        status_.batchComputeSeconds += status_.lastBatchComputeSeconds;
        status_.pendingSeconds = 0.0;
        if (solved && !passesGates(status_.lastResult)) {
            // Biased (road bank) or poorly determined: keep the published value.
            ++status_.gatedBatches;
        } else if (solved) {
            status_.stiffness = status_.lastResult.stiffness;
            if (!coupled()) {
                status_.stiffness.semitrailer = 0.0;
            }
            status_.fromBatch = true;
            ++status_.batches;
            remembered_[coupled() ? 1 : 0] = {true, loads_, status_.stiffness};
            announce_ = true;
        }
    }
    if (!announce_) {
        return std::nullopt;
    }
    announce_ = false;
    PeriodicDirectUpdate update;
    update.time = time;
    update.configuration = configuration_;
    update.stiffness = status_.stiffness;
    update.fromBatch = status_.fromBatch;
    return update;
}

const PeriodicDirectStatus& PeriodicDirectIdentifier::status() const noexcept {
    return status_;
}

Parameters PeriodicDirectIdentifier::parameters() const {
    auto vehicle = withStiffness(vehicle_, status_.stiffness);
    if (!coupled()) {
        vehicle.m2 = 0.0;
        vehicle.iz2 = 0.0;
        vehicle.c2r = 0.0;
    }
    return vehicle;
}

}  // namespace truck_model
