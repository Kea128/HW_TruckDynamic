#include "truck_model/stiffness_direct_calibration.hpp"

#include "truck_model/dense_linear_algebra.hpp"
#include "truck_model/linear_discretization.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace truck_model {
namespace {

// Overflow guard behind the det A_p check: beyond these the open-loop response
// has diverged and the candidate is rejected.
constexpr double kDivergedYawRate = 5.0;       // [rad/s]
constexpr double kDivergedArticulation = 1.5;  // [rad]
// Floor of a fitted variance factor, against errors that are exactly zero.
constexpr double kMinimumNoiseScale = 1.0e-12;

struct SpeedModel {
    DynamicLinearModel continuous{};
    DiscreteDynamicModel discrete{};
    bool stable{};
};

// (K27) and its step matrices are evaluated in 0.01 m/s speed bins; steps are
// keyed to 1 us.
constexpr double kSpeedBin = 0.01;  // [m/s]

std::pair<long long, long long> speedKey(double speed, double step) {
    return {std::llround(speed / kSpeedBin), std::llround(step * 1.0e6)};
}

// det A_p of the (K27) model: stable models have det > 0; it changes sign
// where the speed crosses the critical speed (S15).
double determinant(const Matrix<4, 4>& a) {
    double m[4][4];
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            m[i][j] = a[i][j];
        }
    }
    double det = 1.0;
    for (std::size_t c = 0; c < 4; ++c) {
        std::size_t pivot = c;
        for (std::size_t r = c + 1; r < 4; ++r) {
            if (std::abs(m[r][c]) > std::abs(m[pivot][c])) {
                pivot = r;
            }
        }
        if (m[pivot][c] == 0.0) {
            return 0.0;
        }
        if (pivot != c) {
            for (std::size_t j = 0; j < 4; ++j) {
                std::swap(m[c][j], m[pivot][j]);
            }
            det = -det;
        }
        det *= m[c][c];
        for (std::size_t r = c + 1; r < 4; ++r) {
            const double f = m[r][c] / m[c][c];
            for (std::size_t j = c; j < 4; ++j) {
                m[r][j] -= f * m[c][j];
            }
        }
    }
    return det;
}

double median(std::vector<double> values) {
    const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
    std::nth_element(values.begin(), middle, values.end());
    double value = *middle;
    if (values.size() % 2 == 0) {
        value = 0.5 * (value + *std::max_element(values.begin(), middle));
    }
    return value;
}

double huberWeight(double z, double huber) {
    return huber > 0.0 && z > huber ? huber / z : 1.0;
}

// One channel's errors d_m with configured variances S_m, explained by a
// common location (an offset) and variance factor lambda; the channel's part
// of the criterion is sum(2 rho(z_m) + ln(lambda S_m)), z_m = (d_m - location)
// / sqrt(lambda S_m). Quadratic rho: location and lambda minimize it (closed
// form). Huber rho beyond `huber`: the location minimizes it, lambda is the
// squared normalized median absolute deviation, which gross errors cannot
// inflate.
struct ChannelFit {
    double location{};
    double scale{1.0};
    double cost{};
};

template <class Variance>
ChannelFit fitChannel(const std::vector<double>& d, const Variance& variance, bool fitLocation,
                      bool fitScale, double huber) {
    ChannelFit fit;
    const std::size_t n = d.size();
    if (n == 0) {
        return fit;
    }
    if (!(huber > 0.0)) {
        if (fitLocation) {
            double numerator = 0.0;
            double denominator = 0.0;
            for (std::size_t m = 0; m < n; ++m) {
                numerator += d[m] / variance(m);
                denominator += 1.0 / variance(m);
            }
            fit.location = numerator / denominator;
        }
        if (fitScale) {
            double sum = 0.0;
            for (std::size_t m = 0; m < n; ++m) {
                const double e = d[m] - fit.location;
                sum += e * e / variance(m);
            }
            fit.scale = std::max(sum / static_cast<double>(n), kMinimumNoiseScale);
        }
    } else {
        const auto robustScale = [&](double location) {
            std::vector<double> deviation(n);
            for (std::size_t m = 0; m < n; ++m) {
                deviation[m] = std::abs(d[m] - location) / std::sqrt(variance(m));
            }
            const double mad = 1.4826 * median(std::move(deviation));
            return std::max(mad * mad, kMinimumNoiseScale);
        };
        // Robust start at the median, then iteratively reweighted location.
        if (fitLocation) {
            fit.location = median(d);
        }
        if (fitScale) {
            fit.scale = robustScale(fit.location);
        }
        for (int iteration = 0; iteration < 50; ++iteration) {
            double location = fit.location;
            if (fitLocation) {
                double numerator = 0.0;
                double denominator = 0.0;
                for (std::size_t m = 0; m < n; ++m) {
                    const double z =
                        std::abs(d[m] - fit.location) / std::sqrt(fit.scale * variance(m));
                    const double w = huberWeight(z, huber) / variance(m);
                    numerator += w * d[m];
                    denominator += w;
                }
                location = numerator / denominator;
            }
            const double scale = fitScale ? robustScale(location) : fit.scale;
            const double spread = std::sqrt(fit.scale * variance(0));
            const bool settled = std::abs(location - fit.location) <= 1.0e-10 * spread &&
                                 std::abs(scale - fit.scale) <= 1.0e-10 * fit.scale;
            fit.location = location;
            fit.scale = scale;
            if (settled || !fitLocation) {
                break;
            }
        }
    }
    double cost = 0.0;
    for (std::size_t m = 0; m < n; ++m) {
        const double v = fit.scale * variance(m);
        const double e = d[m] - fit.location;
        const double z2 = e * e / v;
        const double twoRho = huber > 0.0 && z2 > huber * huber
                                  ? 2.0 * huber * std::sqrt(z2) - huber * huber
                                  : z2;
        cost += twoRho + std::log(v);
    }
    fit.cost = cost;
    return fit;
}

}  // namespace

std::string DirectCalibrationConfig::validationError() const {
    std::ostringstream errors;
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and > 0; ";
        }
    };
    positive(leadIn, "leadIn");
    positive(yawRateNoiseStd, "yawRateNoiseStd");
    positive(accelerationNoiseStd, "accelerationNoiseStd");
    positive(lidarNoiseStd, "lidarNoiseStd");
    positive(maximumLidarDelay, "maximumLidarDelay");
    positive(minimumCoefficient, "minimumCoefficient");
    positive(minimumSpeed, "minimumSpeed");
    if (!(lidarDelayJitterStd >= 0.0) || !std::isfinite(lidarDelayJitterStd)) {
        errors << "lidarDelayJitterStd must be finite and >= 0; ";
    }
    if (!(lidarHuberThreshold >= 0.0) || !std::isfinite(lidarHuberThreshold)) {
        errors << "lidarHuberThreshold must be finite and >= 0; ";
    }
    if (!fitOutputOffsets && !(leadIn > maximumLidarDelay)) {
        errors << "leadIn must exceed maximumLidarDelay when the lidar offset comes from "
                  "the lead-ins; ";
    }
    if (!estimateLidarDelay && !(lidarDelay >= 0.0 && lidarDelay <= maximumLidarDelay)) {
        errors << "lidarDelay must lie in [0, maximumLidarDelay]; ";
    }
    if (!std::isfinite(yawRateBias)) {
        errors << "yawRateBias must be finite; ";
    }
    if (!std::isfinite(imuLeverArm)) {
        errors << "imuLeverArm must be finite; ";
    }
    if (!(maximumCoefficient > minimumCoefficient) || !std::isfinite(maximumCoefficient)) {
        errors << "maximumCoefficient must be finite and > minimumCoefficient; ";
    }
    if (swarm.particles == 0 || swarm.iterations == 0) {
        errors << "swarm needs particles and iterations; ";
    }
    return errors.str();
}

OutputErrorProblem::OutputErrorProblem(const Parameters& vehicle,
                                       std::vector<IdentificationSegment> segments,
                                       const DirectCalibrationConfig& config)
    : vehicle_(vehicle), config_(config) {
    if (const auto error = config.validationError(); !error.empty()) {
        throw std::invalid_argument("DirectCalibrationConfig: " + error);
    }
    if (const auto error = vehicle.validationError(); !error.empty()) {
        throw std::invalid_argument("Parameters: " + error);
    }
    if (segments.empty()) {
        throw std::invalid_argument("OutputErrorProblem: no segments");
    }
    loads_ = staticAxleLoads(vehicle);
    fitYawRateBias_ = config.estimateYawRateBias && config.fitOutputOffsets;
    fitLidarOffset_ = config.fitOutputOffsets;

    // On straight running the true steering, yaw rate and articulation are
    // zero, so their means over the lead-ins are the offsets (section 6.2).
    double steeringSum = 0.0;
    double yawRateSum = 0.0;
    double lidarSum = 0.0;
    for (const auto& segment : segments) {
        if (const auto error = segmentValidationError(segment); !error.empty()) {
            throw std::invalid_argument("OutputErrorProblem: " + error);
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
        if (!fitLidarOffset_) {
            for (const auto& packet : segment.lidar) {
                // Scanned inside the lead-in for every delay up to the maximum.
                const double t = packet.arrivalTime - t0;
                if (t >= config.maximumLidarDelay && t <= config.leadIn) {
                    lidarSum += packet.articulation;
                    ++offsets_.leadInPackets;
                }
            }
        }
    }
    if (!fitLidarOffset_ && offsets_.leadInPackets == 0) {
        throw std::invalid_argument("OutputErrorProblem: no lidar packet inside the lead-ins");
    }
    const double samples = static_cast<double>(offsets_.leadInSamples);
    offsets_.steering = steeringSum / samples;
    if (!config.estimateYawRateBias) {
        offsets_.yawRate = config.yawRateBias;
    } else if (!fitYawRateBias_) {
        offsets_.yawRate = yawRateSum / samples;
    }
    if (!fitLidarOffset_) {
        offsets_.lidar = lidarSum / static_cast<double>(offsets_.leadInPackets);
    }

    for (const auto& segment : segments) {
        Segment out;
        const double t0 = segment.samples.front().time;
        const double end = segment.samples.back().time - t0;
        for (const auto& sample : segment.samples) {
            out.time.push_back(sample.time - t0);
            out.speed.push_back(std::max(sample.speed, config.minimumSpeed));
            out.input.push_back(sample.steering - offsets_.steering);
            out.yawRate.push_back(sample.tractorYawRate - offsets_.yawRate);
            out.lateral.push_back(sample.lateralAcceleration);
        }
        for (const auto& packet : segment.lidar) {
            // Kept only if the scan instant stays inside the segment for every
            // candidate delay, so that every evaluation compares the same data.
            const double t = packet.arrivalTime - t0;
            if (t >= config.maximumLidarDelay && t <= end) {
                out.arrival.push_back(t);
                out.lidar.push_back(packet.articulation - offsets_.lidar);
            }
        }
        slots_ += out.yawRate.size() + out.arrival.size() +
                  (config.useAccelerometer ? out.lateral.size() : 0);
        segments_.push_back(std::move(out));
    }
}

const DirectOffsets& OutputErrorProblem::offsets() const noexcept {
    return offsets_;
}

const std::vector<DirectLeadIn>& OutputErrorProblem::leadIns() const noexcept {
    return leadIns_;
}

const AxleLoads& OutputErrorProblem::loads() const noexcept {
    return loads_;
}

std::size_t OutputErrorProblem::slots() const noexcept {
    return slots_;
}

OutputErrorEvaluation OutputErrorProblem::evaluate(const CorneringStiffness& stiffness,
                                                   double lidarDelay, bool keepErrors) const {
    OutputErrorEvaluation result;
    if (!(stiffness.tractorFront > 0.0) || !(stiffness.tractorRear > 0.0) ||
        !(stiffness.semitrailer > 0.0) || !std::isfinite(lidarDelay)) {
        return result;
    }
    Parameters model = withStiffness(vehicle_, stiffness);
    std::map<std::pair<long long, long long>, SpeedModel> cache;
    bool unstable = false;
    const auto modelFor = [&](double speed, double step) -> const SpeedModel& {
        const auto key = speedKey(speed, step);
        auto it = cache.find(key);
        if (it == cache.end()) {
            model.vx = static_cast<double>(key.first) * kSpeedBin;
            SpeedModel entry;
            entry.continuous = buildDynamicModel(model);
            entry.discrete = discretizeZeroOrderHold(entry.continuous, step);
            entry.stable = determinant(entry.continuous.a) > 0.0;
            it = cache.emplace(key, entry).first;
        }
        unstable = unstable || !it->second.stable;
        return it->second;
    };

    const double yawVariance = config_.yawRateNoiseStd * config_.yawRateNoiseStd;
    const double accelerationVariance =
        config_.accelerationNoiseStd * config_.accelerationNoiseStd;
    const double lidarVariance = config_.lidarNoiseStd * config_.lidarNoiseStd;
    const double jitterVariance = config_.lidarDelayJitterStd * config_.lidarDelayJitterStd;

    // Errors before the closed-form offsets, and the segment of every error
    // for the per-segment diagnostics.
    std::vector<double> yawErrors;
    std::vector<double> lidarErrors;
    std::vector<double> lidarVariances;
    std::vector<double> predicted;
    std::vector<double> measured;
    std::array<std::vector<std::uint32_t>, 3> segmentOf;
    yawErrors.reserve(slots_);
    if (config_.useAccelerometer) {
        predicted.reserve(slots_);
        measured.reserve(slots_);
    }
    for (std::size_t s = 0; s < segments_.size(); ++s) {
        const auto& segment = segments_[s];
        const std::size_t n = segment.time.size();
        std::vector<double> articulation(n);
        std::vector<double> articulationRate(n);
        Vector<4> x{};
        for (std::size_t k = 0; k < n; ++k) {
            const double step = k + 1 < n ? segment.time[k + 1] - segment.time[k]
                                          : segment.time[k] - segment.time[k - 1];
            yawErrors.push_back(segment.yawRate[k] - x[1]);
            if (config_.useAccelerometer) {
                // (D32) at the IMU: vy1dot + U r1 + x_imu r1dot, rows of (K27).
                const auto& at = modelFor(segment.speed[k], step).continuous;
                const double arm = config_.imuLeverArm;
                double lateral = (at.b[0] + arm * at.b[1]) * segment.input[k];
                for (std::size_t j = 0; j < 4; ++j) {
                    lateral += (at.a[0][j] + arm * at.a[1][j]) * x[j];
                }
                predicted.push_back(lateral + segment.speed[k] * x[1]);
                measured.push_back(segment.lateral[k]);
            }
            articulation[k] = x[3];
            articulationRate[k] = x[1] - x[2];
            if (k + 1 < n) {
                const auto& interval =
                    modelFor(0.5 * (segment.speed[k] + segment.speed[k + 1]), step).discrete;
                const double input = 0.5 * (segment.input[k] + segment.input[k + 1]);
                auto next = multiply(interval.a, x);
                for (std::size_t j = 0; j < 4; ++j) {
                    next[j] += interval.b[j] * input;
                }
                x = next;
                if (unstable || !(std::abs(x[1]) < kDivergedYawRate) ||
                    !(std::abs(x[3]) < kDivergedArticulation)) {
                    return OutputErrorEvaluation{};
                }
            }
        }
        for (std::size_t p = 0; p < segment.arrival.size(); ++p) {
            const double scan = segment.arrival[p] - lidarDelay;
            const auto after = std::upper_bound(segment.time.begin(), segment.time.end(), scan);
            std::size_t k = after == segment.time.begin()
                                ? 0
                                : static_cast<std::size_t>(after - segment.time.begin()) - 1;
            k = std::min(k, n - 2);
            const double w = std::clamp(
                (scan - segment.time[k]) / (segment.time[k + 1] - segment.time[k]), 0.0, 1.0);
            const double phi = articulation[k] + w * (articulation[k + 1] - articulation[k]);
            const double rate =
                articulationRate[k] + w * (articulationRate[k + 1] - articulationRate[k]);
            lidarErrors.push_back(segment.lidar[p] - phi);
            lidarVariances.push_back(lidarVariance + jitterVariance * rate * rate);
        }
        if (keepErrors) {
            const auto index = static_cast<std::uint32_t>(s);
            segmentOf[0].insert(segmentOf[0].end(), n, index);
            segmentOf[1].insert(segmentOf[1].end(), segment.arrival.size(), index);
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
        // Scale (body-roll contamination) and bias enter linearly: least
        // squares in closed form for every candidate (section 6.4).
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

    // Offsets, variance factors and robust weights of the three channels.
    const auto yawBase = [yawVariance](std::size_t) { return yawVariance; };
    const auto lidarBase = [&lidarVariances](std::size_t m) { return lidarVariances[m]; };
    const auto accelerationBase = [accelerationVariance](std::size_t) {
        return accelerationVariance;
    };
    const std::array<ChannelFit, 3> fits{
        fitChannel(yawErrors, yawBase, fitYawRateBias_, config_.estimateNoiseLevels, 0.0),
        fitChannel(lidarErrors, lidarBase, fitLidarOffset_, config_.estimateNoiseLevels,
                   config_.lidarHuberThreshold),
        fitChannel(accelerationErrors, accelerationBase, false, config_.estimateNoiseLevels,
                   0.0)};
    result.yawRateBias = offsets_.yawRate + fits[0].location;
    result.lidarOffset = offsets_.lidar + fits[1].location;
    result.cost = fits[0].cost + fits[1].cost + fits[2].cost;
    result.valid = std::isfinite(result.cost);

    const std::array<const std::vector<double>*, 3> channelErrors{&yawErrors, &lidarErrors,
                                                                   &accelerationErrors};
    const auto baseVariance = [&](std::size_t c, std::size_t m) {
        return c == 0 ? yawVariance : c == 1 ? lidarVariances[m] : accelerationVariance;
    };
    if (keepErrors) {
        result.errors.reserve(slots_);
        result.variances.reserve(slots_);
        result.segmentSquares.assign(segments_.size(), {});
        result.segmentCounts.assign(segments_.size(), {});
    }
    for (std::size_t c = 0; c < 3; ++c) {
        const auto& errors = *channelErrors[c];
        const double huber = c == 1 ? config_.lidarHuberThreshold : 0.0;
        result.noiseScale[c] = fits[c].scale;
        result.channelCount[c] = errors.size();
        for (std::size_t m = 0; m < errors.size(); ++m) {
            const double e = errors[m] - fits[c].location;
            const double s = baseVariance(c, m);
            result.channelSquares[c] += e * e / s;
            if (keepErrors) {
                const double z = std::abs(e) / std::sqrt(fits[c].scale * s);
                result.errors.push_back(e);
                result.variances.push_back(fits[c].scale * s / huberWeight(z, huber));
                const auto segment = segmentOf[c][m];
                result.segmentSquares[segment][c] += e * e / s;
                ++result.segmentCounts[segment][c];
            }
        }
    }
    return result;
}

DirectCalibrationResult calibrateCorneringStiffnessDirect(
    const Parameters& vehicle,
    const std::vector<IdentificationSegment>& segments,
    const DirectCalibrationConfig& config) {
    const OutputErrorProblem problem(vehicle, segments, config);
    const auto& loads = problem.loads();
    const std::size_t n = config.estimateLidarDelay ? 4 : 3;
    const double axleLoad[3] = {loads.tractorFront, loads.tractorRear, loads.semitrailer};
    std::vector<double> lower(n);
    std::vector<double> upper(n);
    for (std::size_t i = 0; i < 3; ++i) {
        lower[i] = std::log(config.minimumCoefficient * axleLoad[i]);
        upper[i] = std::log(config.maximumCoefficient * axleLoad[i]);
    }
    if (config.estimateLidarDelay) {
        lower[3] = 0.0;
        upper[3] = config.maximumLidarDelay;
    }
    const auto stiffnessOf = [](const std::vector<double>& t) {
        return CorneringStiffness{std::exp(t[0]), std::exp(t[1]), std::exp(t[2])};
    };
    const auto delayOf = [&config](const std::vector<double>& t) {
        return config.estimateLidarDelay ? t[3] : config.lidarDelay;
    };

    DirectCalibrationResult result;
    const auto cost = [&](const std::vector<double>& t) {
        ++result.evaluations;
        const auto e = problem.evaluate(stiffnessOf(t), delayOf(t));
        return e.valid ? e.cost : std::numeric_limits<double>::infinity();
    };
    const auto swarm = particleSwarm(cost, lower, upper, config.swarm);
    if (!std::isfinite(swarm.bestCost)) {
        throw std::runtime_error(
            "calibrateCorneringStiffnessDirect: no admissible stiffness in the search box");
    }
    result.iterations = swarm.iterations;
    result.swarmHistory = swarm.history;
    result.swarmCost = swarm.bestCost;

    // Forward-difference sensitivities of every error at t (step 0.1 % in
    // ln C, 1 ms in the delay; inward at the upper bound), the closed-form
    // offsets and scales re-fitted at each point.
    const auto sensitivities = [&](const std::vector<double>& t,
                                   const OutputErrorEvaluation& at,
                                   std::vector<std::vector<double>>& out) {
        out.assign(n, {});
        for (std::size_t j = 0; j < n; ++j) {
            double step = 1.0e-3;
            auto shifted = t;
            if (shifted[j] + step > upper[j]) {
                step = -step;
            }
            shifted[j] += step;
            const auto e = problem.evaluate(stiffnessOf(shifted), delayOf(shifted), true);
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
    // sum_m g_m g_m^T / V_m and sum_m g_m e_m / V_m over all errors.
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

    // Levenberg-Marquardt from the swarm optimum (section 6.6): Gauss-Newton
    // steps on the weighted errors with Marquardt damping, each kept only if
    // it lowers J.
    std::vector<double> best = swarm.best;
    double bestCost = swarm.bestCost;
    double damping = 1.0e-3;
    for (std::size_t iteration = 0; iteration < config.refinementIterations; ++iteration) {
        const auto at = problem.evaluate(stiffnessOf(best), delayOf(best), true);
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
        // A decrease of 1e-6 in -2 ln L is far below any statistical meaning.
        if (!accepted || decrease < 1.0e-6) {
            break;
        }
    }
    result.stiffness = stiffnessOf(best);
    result.lidarDelay = delayOf(best);
    result.coordinates = coordinatesFromStiffness(loads, result.stiffness);

    const auto base = problem.evaluate(result.stiffness, result.lidarDelay, true);
    ++result.evaluations;
    result.cost = base.cost;
    result.accelerometerScale = base.accelerometerScale;
    result.accelerometerBias = base.accelerometerBias;
    result.offsets = problem.offsets();
    result.offsets.yawRate = base.yawRateBias;
    result.offsets.lidar = base.lidarOffset;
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

    // Gauss-Newton information of the output error at the optimum (section
    // 6.7): forward-difference sensitivities of every error, variances held.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    result.relativeStd = {nan, nan, nan};
    result.lidarDelayStd = config.estimateLidarDelay ? nan : 0.0;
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
            for (std::size_t i = 0; i < 3; ++i) {
                result.relativeStd[i] = std::sqrt(covariance(i, i));
            }
            if (config.estimateLidarDelay) {
                result.lidarDelayStd = std::sqrt(covariance(3, 3));
            }
            // delta D_i = -D_i delta ln C_i, then k = Pi D (S12).
            const auto d = slipPerLateralAcceleration(loads, result.stiffness);
            Matrix<3, 3> covarianceD{};
            for (std::size_t i = 0; i < 3; ++i) {
                for (std::size_t j = 0; j < 3; ++j) {
                    covarianceD[i][j] = d[i] * d[j] * covariance(i, j);
                }
            }
            const double pi[3][3] = {{1.0, -1.0, 0.0}, {0.0, 1.0, -1.0}, {0.0, 1.0, 0.0}};
            for (std::size_t i = 0; i < 3; ++i) {
                for (std::size_t j = 0; j < 3; ++j) {
                    double sum = 0.0;
                    for (std::size_t a = 0; a < 3; ++a) {
                        for (std::size_t b = 0; b < 3; ++b) {
                            sum += pi[i][a] * covarianceD[a][b] * pi[j][b];
                        }
                    }
                    result.coordinateCovariance[i][j] = sum;
                }
            }
        }
    }
    return result;
}

}  // namespace truck_model
