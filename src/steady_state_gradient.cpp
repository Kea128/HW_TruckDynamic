#include "truck_model/steady_state_gradient.hpp"

#include "truck_model/stiffness_model.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace truck_model {
namespace {

constexpr double kTimeEpsilon = 1.0e-9;

}  // namespace

std::string GradientRegressionConfig::validationError() const {
    std::ostringstream errors;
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
    positive(steadinessWindow, "steadinessWindow");
    positive(maximumYawRateSpread, "maximumYawRateSpread");
    positive(maximumAccelerationSpread, "maximumAccelerationSpread");
    positive(maximumSpeedSpread, "maximumSpeedSpread");
    positive(minimumSpeed, "minimumSpeed");
    positive(maximumLateralAcceleration, "maximumLateralAcceleration");
    nonNegative(articulationSettling, "articulationSettling");
    nonNegative(lidarDelay, "lidarDelay");
    nonNegative(lidarDelayJitter, "lidarDelayJitter");
    nonNegative(decimation, "decimation");
    if (!(forgettingTime > 0.0)) {
        errors << "forgettingTime must be > 0 (infinity for batch); ";
    }
    positive(accelerometerScale, "accelerometerScale");
    if (!std::isfinite(accelerometerBias) || !std::isfinite(yawRateBias)) {
        errors << "biases must be finite; ";
    }
    positive(minimumWeight, "minimumWeight");
    nonNegative(minimumSideWeight, "minimumSideWeight");
    nonNegative(sideThreshold, "sideThreshold");
    return errors.str();
}

void SteadyStateGradientEstimator::Accumulator::add(
    double time,
    double x,
    double z,
    double forgettingTime,
    double sideThreshold) {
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

LinearFit SteadyStateGradientEstimator::Accumulator::solve(
    double minimumWeight,
    double minimumSideWeight) const {
    LinearFit fit;
    fit.weight = weight;
    fit.leftWeight = left;
    fit.rightWeight = right;
    const double determinant = s00 * s11 - s01 * s01;
    if (!(s00 > 2.0) || !(determinant > 1.0e-12 * s00 * std::max(s11, 1.0e-300))) {
        return fit;
    }
    // Normal equations [s00 s01; s01 s11] [offset; gradient] = [b0; b1].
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
    return fit;
}

SteadyStateGradientEstimator::SteadyStateGradientEstimator(
    const Parameters& vehicle,
    GradientRegressionConfig config) {
    configure(vehicle, std::move(config));
}

void SteadyStateGradientEstimator::configure(
    const Parameters& vehicle,
    GradientRegressionConfig config) {
    const auto error = config.validationError();
    if (!error.empty()) {
        throw std::invalid_argument(error);
    }
    if (!(vehicle.a1 > 0.0) || !(vehicle.b1 > 0.0) || !(vehicle.a2 > 0.0) ||
        !(vehicle.b2 > 0.0) || vehicle.d1 < 0.0) {
        throw std::invalid_argument("vehicle geometry is not physical");
    }
    config_ = std::move(config);
    updateWheelbases(vehicle);
    reset();
}

void SteadyStateGradientEstimator::updateWheelbases(const Parameters& vehicle) {
    tractorWheelbase_ = vehicle.a1 + vehicle.b1;
    articulationArm_ = vehicle.a2 + vehicle.b2 - (vehicle.b1 - vehicle.d1);
    if (vehicle.c1f > 0.0 && vehicle.c1r > 0.0 && vehicle.c2r > 0.0) {
        const auto equivalent = equivalentWheelbases(vehicle);
        tractorWheelbase_ = equivalent.tractor;
        articulationArm_ = equivalent.articulation;
    }
}

void SteadyStateGradientEstimator::setWheelbases(double tractor, double articulationArm) {
    if (!(tractor > 0.0) || !std::isfinite(tractor) || !std::isfinite(articulationArm)) {
        throw std::invalid_argument("equivalent wheelbases must be finite, tractor > 0");
    }
    tractorWheelbase_ = tractor;
    articulationArm_ = articulationArm;
}

void SteadyStateGradientEstimator::reset() {
    steering_ = {};
    articulation_ = {};
    accelerometer_ = {};
    beginSegment();
}

void SteadyStateGradientEstimator::beginSegment() {
    window_.clear();
    pending_.clear();
    lastSteeringRecord_ = -std::numeric_limits<double>::infinity();
}

double SteadyStateGradientEstimator::correctedAcceleration(double measured) const {
    return (measured - config_.accelerometerBias) / config_.accelerometerScale;
}

bool SteadyStateGradientEstimator::steadyOver(double start, double end) const {
    if (window_.empty() || window_.front().time > start + kTimeEpsilon ||
        window_.back().time < end - kTimeEpsilon) {
        return false;
    }
    double minRate = std::numeric_limits<double>::infinity();
    double maxRate = -minRate;
    double minAcceleration = minRate;
    double maxAcceleration = -minRate;
    double minSpeed = minRate;
    double maxSpeed = -minRate;
    std::size_t count = 0;
    for (const auto& s : window_) {
        if (s.time < start - kTimeEpsilon || s.time > end + kTimeEpsilon) {
            continue;
        }
        const double a = correctedAcceleration(s.lateralAcceleration);
        if (s.speed < config_.minimumSpeed ||
            std::abs(a) > config_.maximumLateralAcceleration) {
            return false;
        }
        minRate = std::min(minRate, s.tractorYawRate);
        maxRate = std::max(maxRate, s.tractorYawRate);
        minAcceleration = std::min(minAcceleration, a);
        maxAcceleration = std::max(maxAcceleration, a);
        minSpeed = std::min(minSpeed, s.speed);
        maxSpeed = std::max(maxSpeed, s.speed);
        ++count;
    }
    return count >= 2 && maxRate - minRate <= config_.maximumYawRateSpread &&
           maxAcceleration - minAcceleration <= config_.maximumAccelerationSpread &&
           maxSpeed - minSpeed <= config_.maximumSpeedSpread;
}

void SteadyStateGradientEstimator::addSample(const LateralSample& sample) {
    if (!window_.empty() && sample.time < window_.back().time) {
        throw std::invalid_argument("lateral samples must not go back in time");
    }
    window_.push_back(sample);
    const double keep = config_.steadinessWindow + config_.articulationSettling +
                        config_.lidarDelay + config_.lidarDelayJitter + 2.0;
    while (window_.front().time < sample.time - keep) {
        window_.pop_front();
    }

    if (sample.time - lastSteeringRecord_ >= config_.decimation - kTimeEpsilon &&
        steadyOver(sample.time - config_.steadinessWindow, sample.time)) {
        const double rate = sample.tractorYawRate - config_.yawRateBias;
        const double acceleration = correctedAcceleration(sample.lateralAcceleration);
        const double steeringSide = sample.steering - tractorWheelbase_ * rate / sample.speed;
        steering_.add(
            sample.time,
            acceleration,
            steeringSide,
            config_.forgettingTime,
            config_.sideThreshold);
        accelerometer_.add(
            sample.time,
            sample.speed * rate,
            sample.lateralAcceleration,
            config_.forgettingTime,
            config_.sideThreshold);
        lastSteeringRecord_ = sample.time;
        if (observer_) {
            observer_({RegressionRecord::Kind::steering, sample.time, acceleration, steeringSide});
            observer_({RegressionRecord::Kind::accelerometer, sample.time,
                       sample.speed * rate, sample.lateralAcceleration});
        }
    }
    processPendingLidar();
}

void SteadyStateGradientEstimator::addLidar(const LidarPacket& packet) {
    if (!std::isfinite(packet.arrivalTime) || !std::isfinite(packet.articulation)) {
        return;
    }
    pending_.push_back(packet);
    processPendingLidar();
}

void SteadyStateGradientEstimator::processPendingLidar() {
    if (window_.empty()) {
        return;
    }
    std::vector<LidarPacket> keep;
    for (const auto& packet : pending_) {
        const double scan = packet.arrivalTime - config_.lidarDelay;
        const double start =
            scan - config_.steadinessWindow - config_.articulationSettling;
        const double end = scan + config_.lidarDelayJitter;
        if (window_.back().time < end - kTimeEpsilon) {
            keep.push_back(packet);
            continue;
        }
        if (window_.front().time > start + kTimeEpsilon || !steadyOver(start, end)) {
            continue;
        }
        // Linear interpolation of the vehicle channels at the scan instant.
        std::size_t upper = 1;
        while (upper < window_.size() && window_[upper].time < scan) {
            ++upper;
        }
        upper = std::min(upper, window_.size() - 1);
        const auto& lo = window_[upper - 1];
        const auto& hi = window_[upper];
        const double span = hi.time - lo.time;
        const double w = span > 0.0 ? std::clamp((scan - lo.time) / span, 0.0, 1.0) : 0.0;
        const double rate =
            lo.tractorYawRate + w * (hi.tractorYawRate - lo.tractorYawRate) - config_.yawRateBias;
        const double speed = lo.speed + w * (hi.speed - lo.speed);
        const double acceleration = correctedAcceleration(
            lo.lateralAcceleration + w * (hi.lateralAcceleration - lo.lateralAcceleration));
        const double articulationSide = packet.articulation - articulationArm_ * rate / speed;
        articulation_.add(
            scan,
            acceleration,
            articulationSide,
            config_.forgettingTime,
            config_.sideThreshold);
        if (observer_) {
            observer_({RegressionRecord::Kind::articulation, scan, acceleration,
                       articulationSide});
        }
    }
    pending_ = std::move(keep);
}

void SteadyStateGradientEstimator::setObserver(RegressionObserver observer) {
    observer_ = std::move(observer);
}

GradientEstimate SteadyStateGradientEstimator::estimate() const {
    GradientEstimate estimate;
    estimate.steering =
        steering_.solve(config_.minimumWeight, config_.minimumSideWeight);
    estimate.articulation =
        articulation_.solve(config_.minimumWeight, config_.minimumSideWeight);
    estimate.accelerometer =
        accelerometer_.solve(config_.minimumWeight, config_.minimumSideWeight);
    return estimate;
}

const GradientRegressionConfig& SteadyStateGradientEstimator::config() const noexcept {
    return config_;
}

GradientEstimate SteadyStateGradientEstimator::fit(
    const Parameters& vehicle,
    const std::vector<IdentificationSegment>& segments,
    const GradientRegressionConfig& config,
    const RegressionObserver& observer) {
    SteadyStateGradientEstimator estimator(vehicle, config);
    estimator.setObserver(observer);
    for (const auto& segment : segments) {
        estimator.beginSegment();
        for (const auto& packet : segment.lidar) {
            estimator.pending_.push_back(packet);
        }
        for (const auto& sample : segment.samples) {
            estimator.addSample(sample);
        }
    }
    return estimator.estimate();
}

}  // namespace truck_model
