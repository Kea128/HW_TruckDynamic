#include "truck_model/tractor_direct_calibration.hpp"

#include "truck_model/dense_linear_algebra.hpp"
#include "truck_model/linear_discretization.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <utility>

namespace truck_model {
namespace {

// As in the semitrailer scheme: overflow guard behind the stability check,
// 0.01 m/s speed bins, steps keyed to 1 us.
constexpr double kDivergedYawRate = 5.0;  // [rad/s]
constexpr double kMinimumNoiseScale = 1.0e-12;
constexpr double kSpeedBin = 0.01;  // [m/s]

std::pair<long long, long long> speedKey(double speed, double step) {
    return {std::llround(speed / kSpeedBin), std::llround(step * 1.0e6)};
}

struct SpeedModel {
    DynamicLinearModel continuous{};  // (S37b) in the first two rows
    DiscreteDynamicModel discrete{};
    bool stable{};
};

// Quadratic part of the semitrailer scheme's channel fit: optional location
// and variance factor in closed form, cost sum(z^2 + ln(lambda S)).
struct ChannelFit {
    double location{};
    double scale{1.0};
    double cost{};
};

ChannelFit fitChannel(const std::vector<double>& d, double variance, bool fitLocation,
                      bool fitScale) {
    ChannelFit fit;
    const std::size_t n = d.size();
    if (n == 0) {
        return fit;
    }
    if (fitLocation) {
        double numerator = 0.0;
        double denominator = 0.0;
        for (std::size_t m = 0; m < n; ++m) {
            numerator += d[m] / variance;
            denominator += 1.0 / variance;
        }
        fit.location = numerator / denominator;
    }
    if (fitScale) {
        double sum = 0.0;
        for (std::size_t m = 0; m < n; ++m) {
            const double e = d[m] - fit.location;
            sum += e * e / variance;
        }
        fit.scale = std::max(sum / static_cast<double>(n), kMinimumNoiseScale);
    }
    double cost = 0.0;
    for (std::size_t m = 0; m < n; ++m) {
        const double v = fit.scale * variance;
        const double e = d[m] - fit.location;
        cost += e * e / v + std::log(v);
    }
    fit.cost = cost;
    return fit;
}

}  // namespace

TractorOutputErrorProblem::TractorOutputErrorProblem(
    const Parameters& vehicle,
    std::vector<IdentificationSegment> segments,
    const DirectCalibrationConfig& config)
    : vehicle_(vehicle), config_(config) {
    if (const auto error = config.validationError(); !error.empty()) {
        throw std::invalid_argument("DirectCalibrationConfig: " + error);
    }
    if (!(vehicle.iz1 > 0.0) || !std::isfinite(vehicle.iz1) ||
        !(vehicle.tractorRearGroupRadius >= 0.0)) {
        throw std::invalid_argument("Parameters: tractor inertia or group radius not physical");
    }
    if (segments.empty()) {
        throw std::invalid_argument("TractorOutputErrorProblem: no segments");
    }
    loads_ = tractorOnlyAxleLoads(vehicle);
    fitYawRateBias_ = config.estimateYawRateBias && config.fitOutputOffsets;

    // Straight running: the true steering and yaw rate are zero, so their
    // means over the lead-ins are the offsets (section 6.2).
    double steeringSum = 0.0;
    double yawRateSum = 0.0;
    for (const auto& segment : segments) {
        if (const auto error = segmentValidationError(segment); !error.empty()) {
            throw std::invalid_argument("TractorOutputErrorProblem: " + error);
        }
        const double t0 = segment.samples.front().time;
        DirectLeadIn leadIn;
        for (const auto& sample : segment.samples) {
            if (sample.time - t0 > config.leadIn) {
                break;
            }
            leadIn.steering += sample.steering;
            leadIn.yawRate += sample.tractorYawRate;
            ++leadIn.samples;
        }
        steeringSum += leadIn.steering;
        yawRateSum += leadIn.yawRate;
        offsets_.leadInSamples += leadIn.samples;
        leadIn.steering /= static_cast<double>(leadIn.samples);
        leadIn.yawRate /= static_cast<double>(leadIn.samples);
        leadIns_.push_back(leadIn);
    }
    const double samples = static_cast<double>(offsets_.leadInSamples);
    offsets_.steering = steeringSum / samples;
    if (!config.estimateYawRateBias) {
        offsets_.yawRate = config.yawRateBias;
    } else if (!fitYawRateBias_) {
        offsets_.yawRate = yawRateSum / samples;
    }

    for (const auto& segment : segments) {
        Segment out;
        const double t0 = segment.samples.front().time;
        for (const auto& sample : segment.samples) {
            out.time.push_back(sample.time - t0);
            out.speed.push_back(std::max(sample.speed, config.minimumSpeed));
            out.input.push_back(sample.steering - offsets_.steering);
            out.yawRate.push_back(sample.tractorYawRate - offsets_.yawRate);
            out.lateral.push_back(sample.lateralAcceleration);
        }
        slots_ += out.yawRate.size() + (config.useAccelerometer ? out.lateral.size() : 0);
        segments_.push_back(std::move(out));
    }
}

const DirectOffsets& TractorOutputErrorProblem::offsets() const noexcept {
    return offsets_;
}

const std::vector<DirectLeadIn>& TractorOutputErrorProblem::leadIns() const noexcept {
    return leadIns_;
}

const AxleLoads& TractorOutputErrorProblem::loads() const noexcept {
    return loads_;
}

OutputErrorEvaluation TractorOutputErrorProblem::evaluate(const CorneringStiffness& stiffness,
                                                          bool keepErrors) const {
    OutputErrorEvaluation result;
    if (!(stiffness.tractorFront > 0.0) || !(stiffness.tractorRear > 0.0) ||
        !std::isfinite(stiffness.tractorFront) || !std::isfinite(stiffness.tractorRear)) {
        return result;
    }
    Parameters model = vehicle_;
    model.c1f = stiffness.tractorFront;
    model.c1r = stiffness.tractorRear;
    std::map<std::pair<long long, long long>, SpeedModel> cache;
    bool unstable = false;
    const auto modelFor = [&](double speed, double step) -> const SpeedModel& {
        const auto key = speedKey(speed, step);
        auto it = cache.find(key);
        if (it == cache.end()) {
            model.vx = static_cast<double>(key.first) * kSpeedBin;
            const auto tractor = buildTractorModel(model);
            SpeedModel entry;
            for (std::size_t i = 0; i < 2; ++i) {
                entry.continuous.a[i][0] = tractor.a[i][0];
                entry.continuous.a[i][1] = tractor.a[i][1];
                entry.continuous.b[i] = tractor.b[i];
            }
            entry.discrete = discretizeZeroOrderHold(entry.continuous, step);
            // The trace is negative, so det > 0 is stability; it changes sign
            // at the tractor's critical speed.
            entry.stable = tractor.a[0][0] * tractor.a[1][1] - tractor.a[0][1] * tractor.a[1][0] > 0.0;
            it = cache.emplace(key, entry).first;
        }
        unstable = unstable || !it->second.stable;
        return it->second;
    };

    const double yawVariance = config_.yawRateNoiseStd * config_.yawRateNoiseStd;
    const double accelerationVariance =
        config_.accelerationNoiseStd * config_.accelerationNoiseStd;
    std::vector<double> yawErrors;
    std::vector<double> predicted;
    std::vector<double> measured;
    std::array<std::vector<std::uint32_t>, 3> segmentOf;
    yawErrors.reserve(slots_);
    for (std::size_t s = 0; s < segments_.size(); ++s) {
        const auto& segment = segments_[s];
        const std::size_t n = segment.time.size();
        Vector<4> x{};
        for (std::size_t k = 0; k < n; ++k) {
            const double step = k + 1 < n ? segment.time[k + 1] - segment.time[k]
                                          : segment.time[k] - segment.time[k - 1];
            yawErrors.push_back(segment.yawRate[k] - x[1]);
            if (config_.useAccelerometer) {
                // (D32) at the IMU: vy1dot + U r1 + x_imu r1dot, rows of (S37b).
                const auto& at = modelFor(segment.speed[k], step).continuous;
                const double arm = config_.imuLeverArm;
                double lateral = (at.b[0] + arm * at.b[1]) * segment.input[k];
                for (std::size_t j = 0; j < 2; ++j) {
                    lateral += (at.a[0][j] + arm * at.a[1][j]) * x[j];
                }
                predicted.push_back(lateral + segment.speed[k] * x[1]);
                measured.push_back(segment.lateral[k]);
            }
            if (k + 1 < n) {
                const auto& interval =
                    modelFor(0.5 * (segment.speed[k] + segment.speed[k + 1]), step).discrete;
                const double input = 0.5 * (segment.input[k] + segment.input[k + 1]);
                auto next = multiply(interval.a, x);
                for (std::size_t j = 0; j < 4; ++j) {
                    next[j] += interval.b[j] * input;
                }
                x = next;
                if (unstable || !(std::abs(x[1]) < kDivergedYawRate)) {
                    return OutputErrorEvaluation{};
                }
            }
        }
        if (keepErrors) {
            const auto index = static_cast<std::uint32_t>(s);
            segmentOf[0].insert(segmentOf[0].end(), n, index);
            if (config_.useAccelerometer) {
                segmentOf[2].insert(segmentOf[2].end(), n, index);
            }
        }
    }
    if (unstable) {
        return OutputErrorEvaluation{};
    }

    std::vector<double> accelerationErrors;
    if (config_.useAccelerometer && !predicted.empty()) {
        // Scale (body-roll contamination) and bias in closed form (section 6.4).
        double count = 0.0;
        double sp = 0.0;
        double spp = 0.0;
        double sm = 0.0;
        double smp = 0.0;
        for (std::size_t i = 0; i < predicted.size(); ++i) {
            count += 1.0;
            sp += predicted[i];
            spp += predicted[i] * predicted[i];
            sm += measured[i];
            smp += measured[i] * predicted[i];
        }
        const double det = count * spp - sp * sp;
        if (det > 1.0e-12 * count * count) {
            result.accelerometerScale = (count * smp - sp * sm) / det;
            result.accelerometerBias = (spp * sm - sp * smp) / det;
        } else {
            result.accelerometerScale = 1.0;
            result.accelerometerBias = (sm - sp) / count;
        }
        accelerationErrors.resize(predicted.size());
        for (std::size_t i = 0; i < predicted.size(); ++i) {
            accelerationErrors[i] = measured[i] - (result.accelerometerScale * predicted[i] +
                                                   result.accelerometerBias);
        }
    }

    const std::array<ChannelFit, 3> fits{
        fitChannel(yawErrors, yawVariance, fitYawRateBias_, config_.estimateNoiseLevels),
        ChannelFit{},
        fitChannel(accelerationErrors, accelerationVariance, false, config_.estimateNoiseLevels)};
    result.yawRateBias = offsets_.yawRate + fits[0].location;
    result.cost = fits[0].cost + fits[2].cost;
    result.valid = std::isfinite(result.cost);

    const std::array<const std::vector<double>*, 3> channelErrors{&yawErrors, nullptr,
                                                                   &accelerationErrors};
    const double baseVariance[3] = {yawVariance, 0.0, accelerationVariance};
    if (keepErrors) {
        result.errors.reserve(slots_);
        result.variances.reserve(slots_);
        result.segmentSquares.assign(segments_.size(), {});
        result.segmentCounts.assign(segments_.size(), {});
    }
    for (std::size_t c = 0; c < 3; c += 2) {
        const auto& errors = *channelErrors[c];
        result.noiseScale[c] = fits[c].scale;
        result.channelCount[c] = errors.size();
        for (std::size_t m = 0; m < errors.size(); ++m) {
            const double e = errors[m] - fits[c].location;
            const double s = baseVariance[c];
            result.channelSquares[c] += e * e / s;
            if (keepErrors) {
                result.errors.push_back(e);
                result.variances.push_back(fits[c].scale * s);
                const auto segment = segmentOf[c][m];
                result.segmentSquares[segment][c] += e * e / s;
                ++result.segmentCounts[segment][c];
            }
        }
    }
    return result;
}

DirectCalibrationResult calibrateTractorStiffnessDirect(
    const Parameters& vehicle,
    const std::vector<IdentificationSegment>& segments,
    const DirectCalibrationConfig& config) {
    const TractorOutputErrorProblem problem(vehicle, segments, config);
    const auto& loads = problem.loads();
    constexpr std::size_t n = 2;
    const double axleLoad[n] = {loads.tractorFront, loads.tractorRear};
    std::vector<double> lower(n);
    std::vector<double> upper(n);
    for (std::size_t i = 0; i < n; ++i) {
        lower[i] = std::log(config.minimumCoefficient * axleLoad[i]);
        upper[i] = std::log(config.maximumCoefficient * axleLoad[i]);
    }
    const auto stiffnessOf = [](const std::vector<double>& t) {
        return CorneringStiffness{std::exp(t[0]), std::exp(t[1]), 0.0};
    };

    DirectCalibrationResult result;
    const auto cost = [&](const std::vector<double>& t) {
        ++result.evaluations;
        const auto e = problem.evaluate(stiffnessOf(t));
        return e.valid ? e.cost : std::numeric_limits<double>::infinity();
    };
    const auto swarm = particleSwarm(cost, lower, upper, config.swarm);
    if (!std::isfinite(swarm.bestCost)) {
        throw std::runtime_error(
            "calibrateTractorStiffnessDirect: no admissible stiffness in the search box");
    }
    result.iterations = swarm.iterations;
    result.swarmHistory = swarm.history;
    result.swarmCost = swarm.bestCost;

    // Forward-difference sensitivities (0.1 % in ln C, inward at the upper
    // bound), the closed-form offsets and scales re-fitted at each point.
    const auto sensitivities = [&](const std::vector<double>& t, const OutputErrorEvaluation& at,
                                   std::vector<std::vector<double>>& out) {
        out.assign(n, {});
        for (std::size_t j = 0; j < n; ++j) {
            double step = 1.0e-3;
            auto shifted = t;
            if (shifted[j] + step > upper[j]) {
                step = -step;
            }
            shifted[j] += step;
            const auto e = problem.evaluate(stiffnessOf(shifted), true);
            ++result.evaluations;
            if (!e.valid || e.errors.size() != at.errors.size()) {
                return false;
            }
            out[j].resize(at.errors.size());
            for (std::size_t m = 0; m < at.errors.size(); ++m) {
                out[j][m] = (e.errors[m] - at.errors[m]) / step;
            }
        }
        return true;
    };
    const auto normalEquations = [&](const OutputErrorEvaluation& at,
                                     const std::vector<std::vector<double>>& g,
                                     DenseMatrix& information, std::vector<double>& gradient) {
        information = DenseMatrix(n, n);
        gradient.assign(n, 0.0);
        for (std::size_t m = 0; m < at.errors.size(); ++m) {
            for (std::size_t i = 0; i < n; ++i) {
                gradient[i] += g[i][m] * at.errors[m] / at.variances[m];
                for (std::size_t j = 0; j < n; ++j) {
                    information(i, j) += g[i][m] * g[j][m] / at.variances[m];
                }
            }
        }
    };

    // Levenberg-Marquardt from the swarm optimum, steps kept only if J drops.
    std::vector<double> best = swarm.best;
    double bestCost = swarm.bestCost;
    double damping = 1.0e-3;
    for (std::size_t iteration = 0; iteration < config.refinementIterations; ++iteration) {
        const auto at = problem.evaluate(stiffnessOf(best), true);
        ++result.evaluations;
        std::vector<std::vector<double>> g;
        if (!at.valid || !sensitivities(best, at, g)) {
            break;
        }
        DenseMatrix information;
        std::vector<double> gradient;
        normalEquations(at, g, information, gradient);
        bool accepted = false;
        double decrease = 0.0;
        for (int attempt = 0; attempt < 8 && !accepted; ++attempt) {
            DenseMatrix damped = information;
            for (std::size_t i = 0; i < n; ++i) {
                damped(i, i) *= 1.0 + damping;
            }
            DenseMatrix factor;
            if (!choleskyFactor(damped, factor)) {
                damping *= 10.0;
                continue;
            }
            std::vector<double> rhs(n);
            for (std::size_t i = 0; i < n; ++i) {
                rhs[i] = -gradient[i];
            }
            const auto step = choleskySolve(factor, rhs);
            auto trial = best;
            for (std::size_t i = 0; i < n; ++i) {
                trial[i] = std::clamp(best[i] + step[i], lower[i], upper[i]);
            }
            const double trialCost = cost(trial);
            if (trialCost < bestCost) {
                decrease = bestCost - trialCost;
                best = trial;
                bestCost = trialCost;
                damping = std::max(0.1 * damping, 1.0e-9);
                accepted = true;
                ++result.refinementSteps;
            } else {
                damping *= 10.0;
            }
        }
        if (!accepted || decrease < 1.0e-6) {
            break;
        }
    }
    result.stiffness = stiffnessOf(best);
    const double front = loads.tractorFront / (kStiffnessGravity * result.stiffness.tractorFront);
    const double rear = loads.tractorRear / (kStiffnessGravity * result.stiffness.tractorRear);
    result.coordinates = {front - rear, 0.0, rear};

    const auto base = problem.evaluate(result.stiffness, true);
    ++result.evaluations;
    result.cost = base.cost;
    result.accelerometerScale = base.accelerometerScale;
    result.accelerometerBias = base.accelerometerBias;
    result.offsets = problem.offsets();
    result.offsets.yawRate = base.yawRateBias;
    for (std::size_t c = 0; c < 3; ++c) {
        result.normalizedResidual[c] =
            base.channelCount[c] > 0
                ? std::sqrt(base.channelSquares[c] / static_cast<double>(base.channelCount[c]))
                : 0.0;
        result.noiseScale[c] = std::sqrt(base.noiseScale[c]);
    }
    const auto& leadIns = problem.leadIns();
    result.segments.resize(leadIns.size());
    for (std::size_t s = 0; s < leadIns.size(); ++s) {
        auto& out = result.segments[s];
        for (std::size_t c = 0; c < 3; ++c) {
            const auto count = base.segmentCounts[s][c];
            out.normalizedResidual[c] =
                count > 0 ? std::sqrt(base.segmentSquares[s][c] / static_cast<double>(count))
                          : 0.0;
        }
        out.leadInSteering = leadIns[s].steering - result.offsets.steering;
        out.leadInYawRate = leadIns[s].yawRate - result.offsets.yawRate;
    }

    // Gauss-Newton information at the optimum, mapped to (K1, l).
    const double nan = std::numeric_limits<double>::quiet_NaN();
    result.relativeStd = {nan, nan, nan};
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            result.coordinateCovariance[i][j] = nan;
        }
    }
    std::vector<std::vector<double>> sensitivity;
    if (sensitivities(best, base, sensitivity)) {
        DenseMatrix information;
        std::vector<double> gradient;
        normalEquations(base, sensitivity, information, gradient);
        DenseMatrix factor;
        if (choleskyFactor(information, factor)) {
            const auto covariance = choleskyInverse(factor);
            result.relativeStd[0] = std::sqrt(covariance(0, 0));
            result.relativeStd[1] = std::sqrt(covariance(1, 1));
            // delta D_i = -D_i delta ln C_i; (K1, l) = (D1f - D1r, D1r).
            const double vf = front * front * covariance(0, 0);
            const double vr = rear * rear * covariance(1, 1);
            const double cfr = front * rear * covariance(0, 1);
            result.coordinateCovariance[0][0] = vf - 2.0 * cfr + vr;
            result.coordinateCovariance[0][2] = cfr - vr;
            result.coordinateCovariance[2][0] = cfr - vr;
            result.coordinateCovariance[2][2] = vr;
        }
    }
    return result;
}

}  // namespace truck_model
