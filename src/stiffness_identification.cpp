#include "truck_model/stiffness_identification.hpp"

#include "truck_model/deterministic_random.hpp"
#include "truck_model/matrix_exponential.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace truck_model {
namespace {

// Augmented state of (B16): [v_y1, r1, r2, phi, d, delta0, b_r, b_a, phi0].
constexpr std::size_t kStates = 9;
using StateVector = Vector<kStates>;
using StateMatrix = Matrix<kStates, kStates>;

struct Discrete {
    StateMatrix transition{};
    Vector<4> inputGain{};  // multiplies the input at the start of the step
    Vector<4> slopeGain{};  // multiplies its slope over the step
    StateMatrix noise{};
};

// Exact first-order-hold transition over dt: the input is linear inside the
// step, u(t) = u0 + s (t - t0). One 7x7 exponential of
//   [A_K  e_1  B_K  0;  0 0 0 0;  0 0 0 1;  0 0 0 0] dt
// over [x_K, d, u, s] gives all gains (B20); the process noise is the
// trapezoidal rule on [x_K, d] (B21).
Discrete discretize(
    const Matrix<4, 4>& a,
    const Vector<4>& b,
    double dt,
    const Vector<5>& density) {
    Matrix<7, 7> generator{};
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            generator[i][j] = a[i][j] * dt;
        }
        generator[i][5] = b[i] * dt;
    }
    generator[0][4] = dt;  // d enters dv_y1/dt
    generator[5][6] = dt;  // du/dt = s
    const auto e = matrixExponential(generator);

    Discrete out;
    out.transition = identityMatrix<kStates>();
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            out.transition[i][j] = e[i][j];
        }
        out.transition[i][4] = e[i][4];
        out.transition[i][5] = -e[i][5];  // B_K (u - delta0)
        out.inputGain[i] = e[i][5];
        out.slopeGain[i] = e[i][6];
    }
    Matrix<5, 5> f5 = identityMatrix<5>();
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 5; ++j) {
            f5[i][j] = e[i][j];
        }
    }
    for (std::size_t i = 0; i < 5; ++i) {
        for (std::size_t j = 0; j < 5; ++j) {
            double propagated = 0.0;
            for (std::size_t k = 0; k < 5; ++k) {
                propagated += f5[i][k] * density[k] * f5[j][k];
            }
            out.noise[i][j] =
                0.5 * dt * (propagated + (i == j ? density[i] : 0.0));
        }
    }
    return out;
}

struct Filter {
    StateVector x{};
    StateMatrix p{};

    void predict(const Discrete& d, double steering, double slope) {
        StateVector next = multiply(d.transition, x);
        for (std::size_t i = 0; i < 4; ++i) {
            next[i] += d.inputGain[i] * steering + d.slopeGain[i] * slope;
        }
        x = next;
        const auto fp = matrixProduct(d.transition, p);
        StateMatrix result{};
        for (std::size_t i = 0; i < kStates; ++i) {
            for (std::size_t j = 0; j < kStates; ++j) {
                double sum = d.noise[i][j];
                for (std::size_t k = 0; k < kStates; ++k) {
                    sum += fp[i][k] * d.transition[j][k];
                }
                result[i][j] = sum;
            }
        }
        for (std::size_t i = 0; i < kStates; ++i) {
            for (std::size_t j = i + 1; j < kStates; ++j) {
                const double mean = 0.5 * (result[i][j] + result[j][i]);
                result[i][j] = mean;
                result[j][i] = mean;
            }
        }
        p = result;
    }

    // Scalar update y = h x + offset + v, v ~ N(0, r). Returns false when the
    // innovation variance is not positive.
    bool update(
        const StateVector& h,
        double offset,
        double y,
        double r,
        double& innovation,
        double& variance) {
        StateVector ph{};
        for (std::size_t i = 0; i < kStates; ++i) {
            for (std::size_t j = 0; j < kStates; ++j) {
                ph[i] += p[i][j] * h[j];
            }
        }
        double s = r;
        double predicted = offset;
        for (std::size_t i = 0; i < kStates; ++i) {
            s += h[i] * ph[i];
            predicted += h[i] * x[i];
        }
        if (!(s > 0.0) || !std::isfinite(s)) {
            return false;
        }
        innovation = y - predicted;
        variance = s;
        for (std::size_t i = 0; i < kStates; ++i) {
            x[i] += ph[i] * innovation / s;
        }
        for (std::size_t i = 0; i < kStates; ++i) {
            for (std::size_t j = 0; j < kStates; ++j) {
                p[i][j] -= ph[i] * ph[j] / s;
            }
        }
        return true;
    }
};

struct SpeedModel {
    Matrix<4, 4> a{};
    Vector<4> b{};
    double step{-1.0};
    Discrete full{};
};

DenseMatrix symmetricInverse(const DenseMatrix& matrix, const char* what) {
    DenseMatrix lower;
    if (!choleskyFactor(matrix, lower)) {
        throw std::runtime_error(std::string(what) + " is not positive definite");
    }
    return choleskyInverse(lower);
}

}  // namespace

std::string PredictionErrorConfig::validationError() const {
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
    positive(yawRateNoiseStd, "yawRateNoiseStd");
    positive(accelerationNoiseStd, "accelerationNoiseStd");
    positive(lidarNoiseStd, "lidarNoiseStd");
    nonNegative(lidarDelayJitterStd, "lidarDelayJitterStd");
    positive(accelerometerScale, "accelerometerScale");
    if (!std::isfinite(imuLeverArm)) {
        errors << "imuLeverArm must be finite; ";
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
    for (const double offset : initialOffsets) {
        if (!std::isfinite(offset)) {
            errors << "initialOffsets must be finite; ";
            break;
        }
    }
    positive(minimumSpeed, "minimumSpeed");
    nonNegative(delayLower, "delayLower");
    if (!(delayUpper >= delayLower) || !std::isfinite(delayUpper)) {
        errors << "delayUpper must be finite and >= delayLower; ";
    }
    return errors.str();
}

PredictionErrorProblem::PredictionErrorProblem(
    Parameters vehicle,
    std::vector<IdentificationSegment> segments,
    PredictionErrorConfig config)
    : vehicle_(vehicle), config_(std::move(config)), segments_(std::move(segments)) {
    const auto error = config_.validationError();
    if (!error.empty()) {
        throw std::invalid_argument(error);
    }
    if (!(vehicle_.iz1 > 0.0) || !(vehicle_.iz2 > 0.0)) {
        throw std::invalid_argument("vehicle inertias must be > 0");
    }
    loads_ = staticAxleLoads(vehicle_);
    if (segments_.empty()) {
        throw std::invalid_argument("prediction-error problem needs data");
    }
    for (const auto& segment : segments_) {
        const auto segmentError = segmentValidationError(segment);
        if (!segmentError.empty()) {
            throw std::invalid_argument(segmentError);
        }
    }
    for (const auto& segment : segments_) {
        PreparedSegment prepared;
        prepared.source = &segment;
        const double first = segment.samples.front().time;
        const double last = segment.samples.back().time;
        for (const auto& packet : segment.lidar) {
            if (packet.arrivalTime - config_.delayUpper >= first &&
                packet.arrivalTime - config_.delayLower <= last) {
                prepared.lidar.push_back(packet);
            }
        }
        std::stable_sort(
            prepared.lidar.begin(), prepared.lidar.end(),
            [](const LidarPacket& a, const LidarPacket& b) {
                return a.arrivalTime < b.arrivalTime;
            });
        prepared.slotOffset = slots_;
        slots_ += 2 * segment.samples.size() + prepared.lidar.size();
        prepared_.push_back(std::move(prepared));
    }
}

const AxleLoads& PredictionErrorProblem::loads() const noexcept {
    return loads_;
}

const Parameters& PredictionErrorProblem::vehicle() const noexcept {
    return vehicle_;
}

std::size_t PredictionErrorProblem::residualSlots() const noexcept {
    return slots_;
}

const PredictionErrorConfig& PredictionErrorProblem::config() const noexcept {
    return config_;
}

PredictionErrorEvaluation PredictionErrorProblem::evaluate(
    const StiffnessCoordinates& coordinates,
    double lidarDelay,
    bool keepResiduals) const {
    return evaluate(coordinates, lidarDelay, keepResiduals, SampleObserver{});
}

PredictionErrorEvaluation PredictionErrorProblem::evaluate(
    const StiffnessCoordinates& coordinates,
    double lidarDelay,
    bool keepResiduals,
    const SampleObserver& observer) const {
    PredictionErrorEvaluation result;
    if (!coordinatesAdmissible(coordinates) || !(lidarDelay >= config_.delayLower) ||
        !(lidarDelay <= config_.delayUpper)) {
        return result;
    }
    Parameters model = withStiffness(
        vehicle_, stiffnessFromCoordinates(loads_, coordinates));
    if (keepResiduals) {
        result.innovations.assign(slots_, std::numeric_limits<double>::quiet_NaN());
        result.variances.assign(slots_, std::numeric_limits<double>::quiet_NaN());
        result.slotOrder.assign(slots_, -1);
    }

    const Vector<5> density{
        config_.lateralVelocityDensity, config_.yawRateDensity,
        config_.semitrailerYawRateDensity, 0.0, config_.disturbanceDensity};
    std::map<long long, SpeedModel> cache;
    const auto modelFor = [&](double speed, double step) -> const SpeedModel& {
        const double scheduled = std::max(speed, config_.minimumSpeed);
        const long long key = std::llround(scheduled * 100.0);
        auto it = cache.find(key);
        if (it == cache.end()) {
            model.vx = static_cast<double>(key) / 100.0;
            const auto dynamic = buildDynamicModel(model);
            SpeedModel entry;
            entry.a = dynamic.a;
            entry.b = dynamic.b;
            it = cache.emplace(key, entry).first;
        }
        if (step > 0.0 && std::abs(it->second.step - step) > 1.0e-12) {
            it->second.full = discretize(it->second.a, it->second.b, step, density);
            it->second.step = step;
        }
        return it->second;
    };

    const double yawVariance = config_.yawRateNoiseStd * config_.yawRateNoiseStd;
    const double accelerationVariance =
        config_.accelerationNoiseStd * config_.accelerationNoiseStd;
    const double lidarVariance = config_.lidarNoiseStd * config_.lidarNoiseStd;
    const double jitterVariance =
        config_.lidarDelayJitterStd * config_.lidarDelayJitterStd;

    Vector<4> offsets = config_.initialOffsets;
    Matrix<4, 4> offsetCovariance{};
    offsetCovariance[0][0] = config_.steeringOffsetStd * config_.steeringOffsetStd;
    offsetCovariance[1][1] = config_.yawRateBiasStd * config_.yawRateBiasStd;
    offsetCovariance[2][2] = config_.accelerationBiasStd * config_.accelerationBiasStd;
    offsetCovariance[3][3] = config_.lidarOffsetStd * config_.lidarOffsetStd;
    const Vector<4> initialOffsets = offsets;
    const Matrix<4, 4> initialOffsetCovariance = offsetCovariance;

    const auto record = [&](bool use, std::size_t slot, double innovation, double variance) {
        if (!use) {
            return;
        }
        const double normalized = innovation * innovation / variance;
        result.sumSquares += normalized;
        result.logDeterminant += std::log(variance);
        ++result.measurements;
        if (keepResiduals) {
            result.innovations[slot] = innovation;
            result.variances[slot] = variance;
        }
    };

    for (std::size_t segmentIndex = 0; segmentIndex < prepared_.size(); ++segmentIndex) {
        const auto& prepared = prepared_[segmentIndex];
        const auto& samples = prepared.source->samples;
        const std::size_t count = samples.size();
        if (!config_.shareOffsetsAcrossSegments) {
            offsets = initialOffsets;
            offsetCovariance = initialOffsetCovariance;
        }
        Filter filter;
        for (std::size_t i = 0; i < 4; ++i) {
            filter.x[5 + i] = offsets[i];
            for (std::size_t j = 0; j < 4; ++j) {
                filter.p[5 + i][5 + j] = offsetCovariance[i][j];
            }
        }
        filter.x[1] = samples.front().tractorYawRate - offsets[1];
        filter.x[2] = filter.x[1];
        if (!prepared.lidar.empty()) {
            filter.x[3] = prepared.lidar.front().articulation - offsets[3];
        }
        filter.p[0][0] = config_.initialLateralVelocityStd * config_.initialLateralVelocityStd;
        filter.p[1][1] = config_.initialYawRateStd * config_.initialYawRateStd;
        filter.p[2][2] = config_.initialYawRateStd * config_.initialYawRateStd;
        filter.p[3][3] = config_.initialArticulationStd * config_.initialArticulationStd;
        filter.p[4][4] = config_.initialDisturbanceStd * config_.initialDisturbanceStd;

        std::size_t next = 0;
        // (B24)-(B26): yaw-rate and accelerometer rows of one sample.
        const auto measureSample = [&](std::size_t k, const SpeedModel& speedModel) {
            const auto& s = samples[k];
            const bool use = s.speed >= config_.minimumSpeed;
            if (!use) {
                return;
            }
            if (keepResiduals) {
                const auto before = static_cast<std::int64_t>(next);
                result.slotOrder[prepared.slotOffset + 2 * k] = before;
                result.slotOrder[prepared.slotOffset + 2 * k + 1] = before;
            }
            double innovation = 0.0;
            double variance = 0.0;
            StateVector h{};
            h[1] = 1.0;
            h[6] = 1.0;
            if (filter.update(h, 0.0, s.tractorYawRate, yawVariance, innovation, variance)) {
                record(use, prepared.slotOffset + 2 * k, innovation, variance);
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
                                  s.lateralAcceleration, accelerationVariance,
                                  innovation, variance)) {
                    record(use, prepared.slotOffset + 2 * k + 1, innovation, variance);
                }
            }
        };

        measureSample(0, modelFor(samples.front().speed, -1.0));
        if (observer) {
            observer(segmentIndex, 0, filter.x);
        }
        const std::size_t lidarSlot = prepared.slotOffset + 2 * count;
        for (std::size_t k = 0; k + 1 < count; ++k) {
            const auto& s0 = samples[k];
            const auto& s1 = samples[k + 1];
            const double dt = s1.time - s0.time;
            const double speed = 0.5 * (s0.speed + s1.speed);
            // First-order hold of the measured steering between samples.
            const double slope = (s1.steering - s0.steering) / dt;
            const auto steeringAt = [&](double t) {
                return s0.steering + slope * (t - s0.time);
            };
            const SpeedModel& speedModel = modelFor(speed, dt);
            double current = s0.time;
            while (next < prepared.lidar.size()) {
                const double scan = prepared.lidar[next].arrivalTime - lidarDelay;
                if (scan > s1.time) {
                    break;
                }
                const double gap = scan - current;
                if (gap > 1.0e-12) {
                    filter.predict(discretize(speedModel.a, speedModel.b, gap, density),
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
                const bool use = speed >= config_.minimumSpeed;
                if (use && filter.update(h, 0.0, prepared.lidar[next].articulation,
                                         lidarVariance + rate * rate * jitterVariance,
                                         innovation, variance)) {
                    record(use, lidarSlot + next, innovation, variance);
                }
                if (keepResiduals) {
                    result.slotOrder[lidarSlot + next] = static_cast<std::int64_t>(k);
                }
                ++next;
            }
            const double rest = s1.time - current;
            if (std::abs(rest - dt) < 1.0e-12) {
                filter.predict(speedModel.full, s0.steering, slope);
            } else if (rest > 1.0e-12) {
                filter.predict(discretize(speedModel.a, speedModel.b, rest, density),
                               steeringAt(current), slope);
            }
            measureSample(k + 1, speedModel);
            if (observer) {
                observer(segmentIndex, k + 1, filter.x);
            }
        }
        for (std::size_t i = 0; i < 4; ++i) {
            offsets[i] = filter.x[5 + i];
            for (std::size_t j = 0; j < 4; ++j) {
                offsetCovariance[i][j] = filter.p[5 + i][5 + j];
            }
        }
    }
    result.offsets = offsets;
    result.cost = result.sumSquares + result.logDeterminant;
    result.valid = result.measurements > 0 && std::isfinite(result.cost);
    return result;
}

std::string MultiStepConfig::validationError() const {
    std::ostringstream errors;
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and > 0; ";
        }
    };
    positive(horizon, "horizon");
    positive(windowStride, "windowStride");
    positive(outputPeriod, "outputPeriod");
    if (!(settling >= 0.0) || !std::isfinite(settling)) {
        errors << "settling must be finite and >= 0; ";
    }
    return errors.str();
}

MultiStepProblem::MultiStepProblem(
    Parameters vehicle,
    std::vector<IdentificationSegment> segments,
    PredictionErrorConfig prediction,
    MultiStepConfig config,
    double lidarDelay)
    : filter_(vehicle, segments, prediction),
      vehicle_(vehicle),
      loads_(staticAxleLoads(vehicle)),
      segments_(std::move(segments)),
      prediction_(std::move(prediction)),
      config_(config),
      lidarDelay_(lidarDelay) {
    const auto error = config_.validationError();
    if (!error.empty()) {
        throw std::invalid_argument(error);
    }
    if (!(lidarDelay_ >= prediction_.delayLower) || !(lidarDelay_ <= prediction_.delayUpper)) {
        throw std::invalid_argument("multi-step lidar delay outside [delayLower, delayUpper]");
    }
    lidarAt_.resize(segments_.size());
    for (std::size_t s = 0; s < segments_.size(); ++s) {
        const auto& samples = segments_[s].samples;
        const std::size_t n = samples.size();
        lidarAt_[s].assign(n, {});
        if (n < 2) {
            continue;
        }
        const double t0 = samples.front().time;
        const double dt = (samples.back().time - t0) / static_cast<double>(n - 1);
        for (std::size_t i = 0; i < segments_[s].lidar.size(); ++i) {
            const long long k = std::llround(
                (segments_[s].lidar[i].arrivalTime - lidarDelay_ - t0) / dt);
            if (k >= 0 && k < static_cast<long long>(n)) {
                lidarAt_[s][static_cast<std::size_t>(k)].push_back(i);
            }
        }
        const auto steps = static_cast<std::size_t>(std::llround(config_.horizon / dt));
        const auto every = std::max<std::size_t>(
            1, static_cast<std::size_t>(std::llround(config_.outputPeriod / dt)));
        const auto stride = std::max<std::size_t>(
            1, static_cast<std::size_t>(std::llround(config_.windowStride / dt)));
        const auto settle = static_cast<std::size_t>(std::llround(config_.settling / dt));
        if (steps == 0) {
            continue;
        }
        for (std::size_t start = settle; start + steps < n; start += stride) {
            windows_.push_back({s, start, steps, every, slots_});
            for (std::size_t i = 1; i <= steps; ++i) {
                if (i % every == 0) {
                    slots_ += 2;
                }
                slots_ += lidarAt_[s][start + i].size();
            }
        }
    }
}

std::size_t MultiStepProblem::windows() const noexcept {
    return windows_.size();
}

std::size_t MultiStepProblem::residualSlots() const noexcept {
    return slots_;
}

PredictionErrorEvaluation MultiStepProblem::evaluate(
    const StiffnessCoordinates& coordinates,
    bool keepResiduals) const {
    PredictionErrorEvaluation result;
    if (!coordinatesAdmissible(coordinates)) {
        return result;
    }
    // Filtered states at every sample (B27 filter at the same parameters).
    std::vector<std::vector<StateVector>> states(segments_.size());
    for (std::size_t s = 0; s < segments_.size(); ++s) {
        states[s].resize(segments_[s].samples.size());
    }
    const auto run = filter_.evaluate(
        coordinates, lidarDelay_, false,
        [&states](std::size_t s, std::size_t k, const Vector<9>& x) { states[s][k] = x; });
    if (!run.valid) {
        return result;
    }
    Parameters model = withStiffness(vehicle_, stiffnessFromCoordinates(loads_, coordinates));
    const Vector<5> density{
        prediction_.lateralVelocityDensity, prediction_.yawRateDensity,
        prediction_.semitrailerYawRateDensity, 0.0, prediction_.disturbanceDensity};
    std::map<long long, SpeedModel> cache;
    const auto modelFor = [&](double speed, double step) -> const SpeedModel& {
        const double scheduled = std::max(speed, prediction_.minimumSpeed);
        const long long key = std::llround(scheduled * 100.0);
        auto it = cache.find(key);
        if (it == cache.end()) {
            model.vx = static_cast<double>(key) / 100.0;
            const auto dynamic = buildDynamicModel(model);
            SpeedModel entry;
            entry.a = dynamic.a;
            entry.b = dynamic.b;
            it = cache.emplace(key, entry).first;
        }
        if (std::abs(it->second.step - step) > 1.0e-12) {
            it->second.full = discretize(it->second.a, it->second.b, step, density);
            it->second.step = step;
        }
        return it->second;
    };
    const double yawVariance = prediction_.yawRateNoiseStd * prediction_.yawRateNoiseStd;
    const double accelerationVariance =
        prediction_.accelerationNoiseStd * prediction_.accelerationNoiseStd;
    const double lidarVariance = prediction_.lidarNoiseStd * prediction_.lidarNoiseStd;
    if (keepResiduals) {
        result.innovations.assign(slots_, std::numeric_limits<double>::quiet_NaN());
        result.variances.assign(slots_, std::numeric_limits<double>::quiet_NaN());
    }
    const auto record = [&](std::size_t slot, double error, double variance) {
        result.sumSquares += error * error / variance;
        ++result.measurements;
        if (keepResiduals) {
            result.innovations[slot] = error;
            result.variances[slot] = variance;
        }
    };
    for (const auto& w : windows_) {
        const auto& samples = segments_[w.segment].samples;
        const auto& lidar = segments_[w.segment].lidar;
        StateVector x = states[w.segment][w.start];
        std::size_t slot = w.slot;
        for (std::size_t i = 1; i <= w.steps; ++i) {
            const std::size_t k = w.start + i;
            const auto& s0 = samples[k - 1];
            const auto& s1 = samples[k];
            const double dt = s1.time - s0.time;
            const SpeedModel& m = modelFor(0.5 * (s0.speed + s1.speed), dt);
            const double slope = (s1.steering - s0.steering) / dt;
            // Open-loop (B39): offsets and the bank field stay at their
            // filtered values over the horizon.
            StateVector next = multiply(m.full.transition, x);
            for (std::size_t j = 0; j < 4; ++j) {
                next[j] += m.full.inputGain[j] * s0.steering + m.full.slopeGain[j] * slope;
            }
            x = next;
            const bool use = s1.speed >= prediction_.minimumSpeed;
            if (i % w.every == 0) {
                if (use) {
                    record(slot, s1.tractorYawRate - (x[1] + x[6]), yawVariance);
                    if (prediction_.useAccelerometer) {
                        const double scale = prediction_.accelerometerScale;
                        const double arm = prediction_.imuLeverArm;
                        double predicted = 0.0;
                        for (std::size_t j = 0; j < 4; ++j) {
                            predicted += scale * (m.a[0][j] + arm * m.a[1][j]) * x[j];
                        }
                        predicted += scale * s1.speed * x[1];
                        predicted += scale * (m.b[0] + arm * m.b[1]) * (s1.steering - x[5]);
                        predicted += x[7];
                        record(slot + 1, s1.lateralAcceleration - predicted,
                               accelerationVariance);
                    }
                }
                slot += 2;
            }
            for (const std::size_t p : lidarAt_[w.segment][k]) {
                if (use) {
                    record(slot, lidar[p].articulation - (x[3] + x[8]), lidarVariance);
                }
                ++slot;
            }
        }
    }
    result.offsets = run.offsets;
    result.cost = result.sumSquares;
    result.valid = result.measurements > 0 && std::isfinite(result.cost);
    return result;
}

ScoringResult fisherScoring(
    const ResidualFunction& function,
    std::vector<double> theta,
    const std::vector<double>& priorMean,
    const DenseMatrix& priorInformation,
    const ScoringOptions& options) {
    const std::size_t n = theta.size();
    if (n == 0 || priorMean.size() != n || priorInformation.rows() != n ||
        priorInformation.cols() != n) {
        throw std::invalid_argument("fisherScoring: inconsistent dimensions");
    }
    const auto pick = [n](const std::vector<double>& values, double fallback) {
        return values.empty() ? std::vector<double>(n, fallback) : values;
    };
    const auto scale = pick(options.scale, 1.0);
    const auto lower = pick(options.lower, -std::numeric_limits<double>::infinity());
    const auto upper = pick(options.upper, std::numeric_limits<double>::infinity());
    if (scale.size() != n || lower.size() != n || upper.size() != n) {
        throw std::invalid_argument("fisherScoring: option sizes do not match");
    }
    const auto clampBox = [&](std::vector<double> v) {
        for (std::size_t i = 0; i < n; ++i) {
            v[i] = std::clamp(v[i], lower[i], upper[i]);
        }
        return v;
    };
    const auto priorTerm = [&](const std::vector<double>& t) {
        double sum = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = 0; j < n; ++j) {
                sum += (t[i] - priorMean[i]) * priorInformation(i, j) *
                       (t[j] - priorMean[j]);
            }
        }
        return sum;
    };

    ScoringResult result;
    const auto evaluateAt = [&](const std::vector<double>& t) {
        ++result.evaluations;
        return function(t);
    };

    theta = clampBox(theta);
    auto current = evaluateAt(theta);
    if (!current.valid) {
        throw std::runtime_error("fisherScoring: starting point is not admissible");
    }
    double cost = current.cost + priorTerm(theta);
    double damping = options.initialDamping;
    DenseMatrix hessian(n, n);
    DenseMatrix dataHessian(n, n);
    std::vector<double> gradient(n);

    // (B34)-(B35): gradient and expected Hessian of J from forward-difference
    // sensitivities of every innovation and its variance.
    const auto linearize = [&](const PredictionErrorEvaluation& base,
                               const std::vector<double>& t) {
        const std::size_t slots = base.innovations.size();
        std::vector<std::vector<double>> dInnovation(n, std::vector<double>(slots, 0.0));
        std::vector<std::vector<double>> dVariance(n, std::vector<double>(slots, 0.0));
        for (std::size_t j = 0; j < n; ++j) {
            double step = options.finiteDifferenceStep * scale[j];
            auto shifted = t;
            if (shifted[j] + step > upper[j]) {
                step = -step;
            }
            shifted[j] += step;
            auto e = evaluateAt(shifted);
            if (!e.valid) {
                step = -step;
                shifted[j] = t[j] + step;
                e = evaluateAt(shifted);
                if (!e.valid) {
                    throw std::runtime_error(
                        "fisherScoring: cannot difference at the boundary");
                }
            }
            const bool tagged =
                base.slotOrder.size() == slots && e.slotOrder.size() == slots;
            for (std::size_t m = 0; m < slots; ++m) {
                if (tagged && e.slotOrder[m] != base.slotOrder[m]) {
                    // Swapped with a neighbouring update: the residual jumped
                    // instead of varying, so the slot gives no slope here.
                    dInnovation[j][m] = 0.0;
                    dVariance[j][m] = 0.0;
                } else {
                    dInnovation[j][m] = (e.innovations[m] - base.innovations[m]) / step;
                    dVariance[j][m] = (e.variances[m] - base.variances[m]) / step;
                }
            }
        }
        std::fill(gradient.begin(), gradient.end(), 0.0);
        dataHessian = DenseMatrix(n, n);
        for (std::size_t m = 0; m < slots; ++m) {
            const double nu = base.innovations[m];
            const double s = base.variances[m];
            if (!std::isfinite(nu) || !std::isfinite(s)) {
                continue;
            }
            bool usable = true;
            for (std::size_t j = 0; j < n; ++j) {
                usable = usable && std::isfinite(dInnovation[j][m]) &&
                         std::isfinite(dVariance[j][m]);
            }
            if (!usable) {
                continue;
            }
            for (std::size_t i = 0; i < n; ++i) {
                gradient[i] += 2.0 * nu / s * dInnovation[i][m] -
                               nu * nu / (s * s) * dVariance[i][m] +
                               dVariance[i][m] / s;
                for (std::size_t j = 0; j < n; ++j) {
                    dataHessian(i, j) += 2.0 * dInnovation[i][m] * dInnovation[j][m] / s +
                                         dVariance[i][m] * dVariance[j][m] / (s * s);
                }
            }
        }
        hessian = dataHessian;
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = 0; j < n; ++j) {
                gradient[i] += 2.0 * priorInformation(i, j) * (t[j] - priorMean[j]);
                hessian(i, j) += 2.0 * priorInformation(i, j);
            }
        }
    };

    for (int iteration = 0; iteration < options.maximumIterations; ++iteration) {
        linearize(current, theta);
        bool accepted = false;
        while (damping < 1.0e10) {
            DenseMatrix damped = hessian;
            for (std::size_t i = 0; i < n; ++i) {
                damped(i, i) += damping * std::max(hessian(i, i), 1.0e-300);
            }
            DenseMatrix factor;
            if (!choleskyFactor(damped, factor)) {
                damping *= 10.0;
                continue;
            }
            std::vector<double> negative(n);
            for (std::size_t i = 0; i < n; ++i) {
                negative[i] = -gradient[i];
            }
            const auto step = choleskySolve(factor, negative);
            std::vector<double> candidate(n);
            for (std::size_t i = 0; i < n; ++i) {
                candidate[i] = theta[i] + step[i];
            }
            candidate = clampBox(candidate);
            auto trial = evaluateAt(candidate);
            const double trialCost = trial.valid
                                         ? trial.cost + priorTerm(candidate)
                                         : std::numeric_limits<double>::infinity();
            if (trialCost < cost) {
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
                break;
            }
            damping *= 10.0;
        }
        if (!accepted) {
            // No damped step lowers J any further: a stationary point to the
            // resolution of the finite differences.
            result.converged = true;
            break;
        }
        if (result.converged) {
            break;
        }
    }

    linearize(current, theta);
    result.parameters = theta;
    result.cost = cost;
    result.dataInformation = DenseMatrix(n, n);
    DenseMatrix half(n, n);
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = 0; j < n; ++j) {
            result.dataInformation(i, j) = 0.5 * dataHessian(i, j);
            half(i, j) = 0.5 * hessian(i, j);
        }
    }
    result.covariance = symmetricInverse(half, "posterior information");
    return result;
}

std::string CalibrationConfig::validationError() const {
    std::ostringstream errors;
    errors << prior.validationError() << gradient.validationError()
           << prediction.validationError();
    if (!(swarmPriorWidth > 0.0) || !std::isfinite(swarmPriorWidth)) {
        errors << "swarmPriorWidth must be finite and > 0; ";
    }
    if (!(lidarDelay >= prediction.delayLower) || !(lidarDelay <= prediction.delayUpper)) {
        errors << "lidarDelay must lie in [delayLower, delayUpper]; ";
    }
    if (!(lidarDelayPriorStd > 0.0) || !std::isfinite(lidarDelayPriorStd)) {
        errors << "lidarDelayPriorStd must be finite and > 0; ";
    }
    if (!(steadyStatePriorInflation > 0.0) || !std::isfinite(steadyStatePriorInflation)) {
        errors << "steadyStatePriorInflation must be finite and > 0; ";
    }
    if (!(steadyStatePriorFloor > 0.0) || !std::isfinite(steadyStatePriorFloor)) {
        errors << "steadyStatePriorFloor must be finite and > 0; ";
    }
    errors << multiStep.validationError();
    return errors.str();
}

CalibrationResult calibrateCorneringStiffness(
    const Parameters& vehicle,
    const std::vector<IdentificationSegment>& segments,
    const CalibrationConfig& config) {
    const auto error = config.validationError();
    if (!error.empty()) {
        throw std::invalid_argument(error);
    }
    CalibrationResult result;
    result.prior = buildStiffnessPrior(vehicle, config.prior);

    // Scheme B, with the accelerometer scale and bias fitted first. The prior
    // stiffness is the reference for the equivalent wheelbases (S14).
    auto gradientConfig = config.gradient;
    gradientConfig.lidarDelay = config.lidarDelay;
    const auto reference = withStiffness(vehicle, result.prior.stiffness);
    result.gradients =
        SteadyStateGradientEstimator::fit(reference, segments, gradientConfig);
    if (config.calibrateAccelerometer && result.gradients.accelerometer.valid &&
        result.gradients.accelerometer.gradient > 0.0) {
        result.accelerometerCalibrated = true;
        result.accelerometerScale = result.gradients.accelerometer.gradient;
        result.accelerometerBias = result.gradients.accelerometer.offset;
        gradientConfig.accelerometerScale = result.accelerometerScale;
        gradientConfig.accelerometerBias = result.accelerometerBias;
        const auto accelerometer = result.gradients.accelerometer;
        result.gradients =
            SteadyStateGradientEstimator::fit(reference, segments, gradientConfig);
        result.gradients.accelerometer = accelerometer;
    }

    result.start = result.prior.coordinates;
    if (result.gradients.steering.valid) {
        result.start.understeerGradient = result.gradients.steering.gradient;
    }
    if (result.gradients.articulation.valid) {
        result.start.articulationGradient = result.gradients.articulation.gradient;
    }
    if (!coordinatesAdmissible(result.start)) {
        result.start = result.prior.coordinates;
    }

    auto prediction = config.prediction;
    prediction.initialOffsets[1] = config.gradient.yawRateBias;
    if (result.accelerometerCalibrated) {
        prediction.accelerometerScale = result.accelerometerScale;
        prediction.initialOffsets[2] = result.accelerometerBias;
    }
    if (result.gradients.steering.valid) {
        prediction.initialOffsets[0] = result.gradients.steering.offset;
    }
    if (result.gradients.articulation.valid) {
        prediction.initialOffsets[3] = result.gradients.articulation.offset;
    }
    const PredictionErrorProblem problem(vehicle, segments, prediction);

    const bool estimateDelay = config.estimateLidarDelay;
    const std::size_t n = estimateDelay ? 4 : 3;
    std::vector<double> mean{
        result.prior.coordinates.understeerGradient,
        result.prior.coordinates.articulationGradient,
        result.prior.coordinates.slipLevel};
    DenseMatrix priorCovariance(n, n);
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            priorCovariance(i, j) = result.prior.coordinateCovariance[i][j];
        }
    }
    if (config.steadyStatePrior) {
        const auto gradientPrior = [&](std::size_t index, const LinearFit& fit) {
            if (!fit.valid) {
                return;
            }
            const double sigma =
                std::max(config.steadyStatePriorInflation * std::sqrt(fit.covariance[1][1]),
                         config.steadyStatePriorFloor);
            mean[index] = fit.gradient;
            for (std::size_t j = 0; j < 3; ++j) {
                priorCovariance(index, j) = 0.0;
                priorCovariance(j, index) = 0.0;
            }
            priorCovariance(index, index) = sigma * sigma;
        };
        gradientPrior(0, result.gradients.steering);
        gradientPrior(1, result.gradients.articulation);
    }
    if (estimateDelay) {
        mean.push_back(config.lidarDelay);
        priorCovariance(3, 3) = config.lidarDelayPriorStd * config.lidarDelayPriorStd;
    }
    const auto priorInformation = symmetricInverse(priorCovariance, "prior covariance");
    std::vector<double> scale(n);
    for (std::size_t i = 0; i < n; ++i) {
        scale[i] = std::sqrt(priorCovariance(i, i));
    }
    const auto coordinatesOf = [](const std::vector<double>& t) {
        return StiffnessCoordinates{t[0], t[1], t[2]};
    };
    const auto delayOf = [&](const std::vector<double>& t) {
        return estimateDelay ? t[3] : config.lidarDelay;
    };
    const auto priorTerm = [&](const std::vector<double>& t) {
        double sum = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = 0; j < n; ++j) {
                sum += (t[i] - mean[i]) * priorInformation(i, j) * (t[j] - mean[j]);
            }
        }
        return sum;
    };
    const auto fullCost = [&](const std::vector<double>& t) {
        const auto e = problem.evaluate(coordinatesOf(t), delayOf(t));
        return e.valid ? e.cost + priorTerm(t) : std::numeric_limits<double>::infinity();
    };

    std::vector<double> best{
        result.start.understeerGradient, result.start.articulationGradient,
        result.start.slipLevel};
    if (estimateDelay) {
        best.push_back(config.lidarDelay);
    }
    const std::vector<double> startVector = best;

    if (config.runSwarm) {
        std::vector<IdentificationSegment> subset;
        if (config.swarmSegments.empty()) {
            subset = segments;
        } else {
            for (const std::size_t index : config.swarmSegments) {
                if (index >= segments.size()) {
                    throw std::invalid_argument("swarmSegments index out of range");
                }
                subset.push_back(segments[index]);
            }
        }
        const PredictionErrorProblem swarmProblem(vehicle, std::move(subset), prediction);
        const auto swarmCost = [&](const std::vector<double>& t) {
            const auto e = swarmProblem.evaluate(coordinatesOf(t), delayOf(t));
            return e.valid ? e.cost + priorTerm(t)
                           : std::numeric_limits<double>::infinity();
        };
        std::vector<double> lower(n);
        std::vector<double> upper(n);
        for (std::size_t i = 0; i < 3; ++i) {
            lower[i] = std::min(mean[i] - config.swarmPriorWidth * scale[i],
                                startVector[i] - 0.5 * scale[i]);
            upper[i] = std::max(mean[i] + config.swarmPriorWidth * scale[i],
                                startVector[i] + 0.5 * scale[i]);
        }
        if (estimateDelay) {
            lower[3] = std::max(prediction.delayLower, 0.02);
            upper[3] = std::min(prediction.delayUpper, 0.58);
        }
        const auto swarm =
            particleSwarm(swarmCost, lower, upper, config.swarm, &startVector);
        result.swarmBest = coordinatesOf(swarm.best);
        result.swarmLidarDelay = delayOf(swarm.best);
        result.swarmCost = swarm.bestCost;
        result.swarmEvaluations = swarm.evaluations;
        result.swarmHistory = swarm.history;
        if (fullCost(swarm.best) < fullCost(startVector)) {
            best = swarm.best;
        }
    }

    auto scoring = config.scoring;
    if (scoring.scale.empty()) {
        scoring.scale = scale;
    }
    if (scoring.lower.empty() || scoring.upper.empty()) {
        scoring.lower.assign(n, -std::numeric_limits<double>::infinity());
        scoring.upper.assign(n, std::numeric_limits<double>::infinity());
        if (estimateDelay) {
            scoring.lower[3] = prediction.delayLower;
            scoring.upper[3] = prediction.delayUpper;
        }
    }
    const ResidualFunction residuals = [&](const std::vector<double>& t) {
        return problem.evaluate(coordinatesOf(t), delayOf(t), true);
    };
    const auto solved = fisherScoring(residuals, best, mean, priorInformation, scoring);

    result.coordinates = coordinatesOf(solved.parameters);
    result.lidarDelay = delayOf(solved.parameters);
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            result.coordinateCovariance[i][j] = solved.covariance(i, j);
        }
    }
    result.lidarDelayStd = estimateDelay ? std::sqrt(solved.covariance(3, 3)) : 0.0;
    result.predictionErrorCoordinates = result.coordinates;
    result.predictionErrorCovariance = result.coordinateCovariance;

    // Stage E: the multi-step criterion from the stage D solution, at the
    // stage D delay; the tyre prior keeps regularizing.
    if (config.multiStepRefinement) {
        const double delay =
            std::clamp(result.lidarDelay, prediction.delayLower, prediction.delayUpper);
        const MultiStepProblem multiStep(vehicle, segments, prediction, config.multiStep, delay);
        if (multiStep.windows() > 0) {
            DenseMatrix block(3, 3);
            for (std::size_t i = 0; i < 3; ++i) {
                for (std::size_t j = 0; j < 3; ++j) {
                    block(i, j) = priorCovariance(i, j);
                }
            }
            auto options = config.scoring;
            options.scale = {scale[0], scale[1], scale[2]};
            options.lower.assign(3, -std::numeric_limits<double>::infinity());
            options.upper.assign(3, std::numeric_limits<double>::infinity());
            const ResidualFunction stepResiduals = [&](const std::vector<double>& t) {
                return multiStep.evaluate(coordinatesOf(t), true);
            };
            const auto refined = fisherScoring(
                stepResiduals,
                {result.coordinates.understeerGradient, result.coordinates.articulationGradient,
                 result.coordinates.slipLevel},
                {mean[0], mean[1], mean[2]}, symmetricInverse(block, "prior covariance"),
                options);
            const auto candidate = coordinatesOf(refined.parameters);
            if (coordinatesAdmissible(candidate)) {
                const double d[3] = {
                    candidate.understeerGradient - result.coordinates.understeerGradient,
                    candidate.articulationGradient - result.coordinates.articulationGradient,
                    candidate.slipLevel - result.coordinates.slipLevel};
                for (std::size_t i = 0; i < 3; ++i) {
                    for (std::size_t j = 0; j < 3; ++j) {
                        result.coordinateCovariance[i][j] += d[i] * d[j];
                    }
                }
                result.coordinates = candidate;
                result.multiStepApplied = true;
                result.multiStepIterations = refined.iterations;
            }
        }
    }

    result.stiffness = stiffnessFromCoordinates(problem.loads(), result.coordinates);
    const auto jacobian = stiffnessJacobian(problem.loads(), result.coordinates);
    result.stiffnessCovariance = matrixProduct(
        matrixProduct(jacobian, result.coordinateCovariance), transposed(jacobian));
    result.offsets = problem.evaluate(result.coordinates, result.lidarDelay).offsets;
    result.cost = solved.cost;
    result.iterations = solved.iterations;
    result.converged = solved.converged;
    result.evaluations = solved.evaluations;

    DenseMatrix scaled(n, n);
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = 0; j < n; ++j) {
            scaled(i, j) = scale[i] * solved.dataInformation(i, j) * scale[j];
        }
    }
    symmetricEigen(scaled, result.informationEigenvalues, result.informationEigenvectors);
    result.informationScale = scale;
    return result;
}

}  // namespace truck_model
