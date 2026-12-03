#include "truck_model/tractor_prediction_error.hpp"

#include "truck_model/matrix_exponential.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace truck_model {
namespace {

// Augmented state: [v_y1, r1, d, delta0, b_r, b_a].
constexpr std::size_t kStates = 6;
using StateVector = Vector<kStates>;
using StateMatrix = Matrix<kStates, kStates>;

struct Discrete {
    StateMatrix transition{};
    Vector<2> inputGain{};  // multiplies the input at the start of the step
    Vector<2> slopeGain{};  // multiplies its slope over the step
    StateMatrix noise{};
};

// Exact first-order hold over dt, as in PredictionErrorProblem: one 5x5
// exponential of [A  e_1  B  0;  0 0 0 0;  0 0 0 1;  0 0 0 0] dt over
// [x, d, u, s]; the process noise is the trapezoidal rule on [x, d].
Discrete discretize(
    const Matrix<2, 2>& a,
    const Vector<2>& b,
    double dt,
    const Vector<3>& density) {
    Matrix<5, 5> generator{};
    for (std::size_t i = 0; i < 2; ++i) {
        for (std::size_t j = 0; j < 2; ++j) {
            generator[i][j] = a[i][j] * dt;
        }
        generator[i][3] = b[i] * dt;
    }
    generator[0][2] = dt;  // d enters dv_y1/dt
    generator[3][4] = dt;  // du/dt = s
    const auto e = matrixExponential(generator);

    Discrete out;
    out.transition = identityMatrix<kStates>();
    for (std::size_t i = 0; i < 2; ++i) {
        for (std::size_t j = 0; j < 2; ++j) {
            out.transition[i][j] = e[i][j];
        }
        out.transition[i][2] = e[i][2];
        out.transition[i][3] = -e[i][3];  // B (u - delta0)
        out.inputGain[i] = e[i][3];
        out.slopeGain[i] = e[i][4];
    }
    Matrix<3, 3> f3 = identityMatrix<3>();
    for (std::size_t i = 0; i < 2; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            f3[i][j] = e[i][j];
        }
    }
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            double propagated = 0.0;
            for (std::size_t k = 0; k < 3; ++k) {
                propagated += f3[i][k] * density[k] * f3[j][k];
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
        for (std::size_t i = 0; i < 2; ++i) {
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
    Matrix<2, 2> a{};
    Vector<2> b{};
    double step{-1.0};
    Discrete full{};
};

}  // namespace

TractorPredictionErrorProblem::TractorPredictionErrorProblem(
    Parameters vehicle,
    std::vector<IdentificationSegment> segments,
    PredictionErrorConfig config)
    : vehicle_(vehicle), config_(std::move(config)), segments_(std::move(segments)) {
    const auto error = config_.validationError();
    if (!error.empty()) {
        throw std::invalid_argument(error);
    }
    if (!(vehicle_.iz1 > 0.0) || !std::isfinite(vehicle_.iz1)) {
        throw std::invalid_argument("tractor inertia must be > 0");
    }
    loads_ = tractorOnlyAxleLoads(vehicle_);
    if (segments_.empty()) {
        throw std::invalid_argument("prediction-error problem needs data");
    }
    for (const auto& segment : segments_) {
        const auto segmentError = segmentValidationError(segment);
        if (!segmentError.empty()) {
            throw std::invalid_argument(segmentError);
        }
        slots_ += 2 * segment.samples.size();
    }
}

const AxleLoads& TractorPredictionErrorProblem::loads() const noexcept {
    return loads_;
}

std::size_t TractorPredictionErrorProblem::residualSlots() const noexcept {
    return slots_;
}

PredictionErrorEvaluation TractorPredictionErrorProblem::evaluate(
    const StiffnessCoordinates& coordinates,
    bool keepResiduals) const {
    PredictionErrorEvaluation result;
    const double front = coordinates.understeerGradient + coordinates.slipLevel;
    const double rear = coordinates.slipLevel;
    if (!(front > 0.0) || !(rear > 0.0) || !std::isfinite(front) || !std::isfinite(rear)) {
        return result;
    }
    Parameters model = vehicle_;
    model.c1f = loads_.tractorFront / (kStiffnessGravity * front);
    model.c1r = loads_.tractorRear / (kStiffnessGravity * rear);
    if (keepResiduals) {
        result.innovations.assign(slots_, std::numeric_limits<double>::quiet_NaN());
        result.variances.assign(slots_, std::numeric_limits<double>::quiet_NaN());
        result.slotOrder.assign(slots_, -1);
    }

    const Vector<3> density{
        config_.lateralVelocityDensity, config_.yawRateDensity, config_.disturbanceDensity};
    std::map<long long, SpeedModel> cache;
    const auto modelFor = [&](double speed, double step) -> const SpeedModel& {
        const double scheduled = std::max(speed, config_.minimumSpeed);
        const long long key = std::llround(scheduled * 100.0);
        auto it = cache.find(key);
        if (it == cache.end()) {
            model.vx = static_cast<double>(key) / 100.0;
            const auto dynamic = buildTractorModel(model);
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

    Vector<3> offsets{config_.initialOffsets[0], config_.initialOffsets[1],
                      config_.initialOffsets[2]};
    Matrix<3, 3> offsetCovariance{};
    offsetCovariance[0][0] = config_.steeringOffsetStd * config_.steeringOffsetStd;
    offsetCovariance[1][1] = config_.yawRateBiasStd * config_.yawRateBiasStd;
    offsetCovariance[2][2] = config_.accelerationBiasStd * config_.accelerationBiasStd;
    const Vector<3> initialOffsets = offsets;
    const Matrix<3, 3> initialOffsetCovariance = offsetCovariance;

    const auto record = [&](std::size_t slot, double innovation, double variance) {
        result.sumSquares += innovation * innovation / variance;
        result.logDeterminant += std::log(variance);
        ++result.measurements;
        if (keepResiduals) {
            result.innovations[slot] = innovation;
            result.variances[slot] = variance;
        }
    };

    std::size_t slotOffset = 0;
    for (const auto& segment : segments_) {
        const auto& samples = segment.samples;
        const std::size_t count = samples.size();
        if (!config_.shareOffsetsAcrossSegments) {
            offsets = initialOffsets;
            offsetCovariance = initialOffsetCovariance;
        }
        Filter filter;
        for (std::size_t i = 0; i < 3; ++i) {
            filter.x[3 + i] = offsets[i];
            for (std::size_t j = 0; j < 3; ++j) {
                filter.p[3 + i][3 + j] = offsetCovariance[i][j];
            }
        }
        filter.x[1] = samples.front().tractorYawRate - offsets[1];
        filter.p[0][0] = config_.initialLateralVelocityStd * config_.initialLateralVelocityStd;
        filter.p[1][1] = config_.initialYawRateStd * config_.initialYawRateStd;
        filter.p[2][2] = config_.initialDisturbanceStd * config_.initialDisturbanceStd;

        // (B24)-(B26) for the tractor alone: yaw-rate and accelerometer rows.
        const auto measureSample = [&](std::size_t k, const SpeedModel& speedModel) {
            const auto& s = samples[k];
            if (!(s.speed >= config_.minimumSpeed)) {
                return;
            }
            if (keepResiduals) {
                result.slotOrder[slotOffset + 2 * k] = static_cast<std::int64_t>(k);
                result.slotOrder[slotOffset + 2 * k + 1] = static_cast<std::int64_t>(k);
            }
            double innovation = 0.0;
            double variance = 0.0;
            StateVector h{};
            h[1] = 1.0;
            h[4] = 1.0;
            if (filter.update(h, 0.0, s.tractorYawRate, yawVariance, innovation, variance)) {
                record(slotOffset + 2 * k, innovation, variance);
            }
            if (config_.useAccelerometer) {
                const double scale = config_.accelerometerScale;
                const double arm = config_.imuLeverArm;
                StateVector row{};
                for (std::size_t i = 0; i < 2; ++i) {
                    row[i] = scale * (speedModel.a[0][i] + arm * speedModel.a[1][i]);
                }
                row[1] += scale * s.speed;
                const double feedthrough = speedModel.b[0] + arm * speedModel.b[1];
                row[3] = -scale * feedthrough;
                row[5] = 1.0;
                if (filter.update(row, scale * feedthrough * s.steering,
                                  s.lateralAcceleration, accelerationVariance,
                                  innovation, variance)) {
                    record(slotOffset + 2 * k + 1, innovation, variance);
                }
            }
        };

        measureSample(0, modelFor(samples.front().speed, -1.0));
        for (std::size_t k = 0; k + 1 < count; ++k) {
            const auto& s0 = samples[k];
            const auto& s1 = samples[k + 1];
            const double dt = s1.time - s0.time;
            const double speed = 0.5 * (s0.speed + s1.speed);
            // First-order hold of the measured steering between samples.
            const double slope = (s1.steering - s0.steering) / dt;
            const SpeedModel& speedModel = modelFor(speed, dt);
            filter.predict(speedModel.full, s0.steering, slope);
            measureSample(k + 1, speedModel);
        }
        for (std::size_t i = 0; i < 3; ++i) {
            offsets[i] = filter.x[3 + i];
            for (std::size_t j = 0; j < 3; ++j) {
                offsetCovariance[i][j] = filter.p[3 + i][3 + j];
            }
        }
        slotOffset += 2 * count;
    }
    result.offsets = {offsets[0], offsets[1], offsets[2], 0.0};
    result.cost = result.sumSquares + result.logDeterminant;
    result.valid = result.measurements > 0 && std::isfinite(result.cost);
    return result;
}

}  // namespace truck_model
