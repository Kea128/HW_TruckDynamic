#include "schemes.hpp"

#include "truck_model/dense_linear_algebra.hpp"
#include "truck_model/matrix_exponential.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace stiffness_study::schemes {
namespace {

namespace tk = truck_model;

double secondsSince(const std::chrono::steady_clock::time_point& start) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

// Scalar Kalman update y = h x + offset + v, v ~ N(0, r).
template <std::size_t N>
bool scalarUpdate(tk::Vector<N>& x, tk::Matrix<N, N>& p, const tk::Vector<N>& h,
                  double offset, double y, double r, double& innovation, double& variance) {
    tk::Vector<N> ph{};
    for (std::size_t i = 0; i < N; ++i) {
        for (std::size_t j = 0; j < N; ++j) {
            ph[i] += p[i][j] * h[j];
        }
    }
    double s = r;
    double predicted = offset;
    for (std::size_t i = 0; i < N; ++i) {
        s += h[i] * ph[i];
        predicted += h[i] * x[i];
    }
    if (!(s > 0.0) || !std::isfinite(s)) {
        return false;
    }
    innovation = y - predicted;
    variance = s;
    for (std::size_t i = 0; i < N; ++i) {
        x[i] += ph[i] * innovation / s;
    }
    for (std::size_t i = 0; i < N; ++i) {
        for (std::size_t j = 0; j < N; ++j) {
            p[i][j] -= ph[i] * ph[j] / s;
        }
    }
    return true;
}

template <std::size_t N>
void propagate(tk::Matrix<N, N>& p, const tk::Matrix<N, N>& f) {
    const auto fp = tk::matrixProduct(f, p);
    tk::Matrix<N, N> result{};
    for (std::size_t i = 0; i < N; ++i) {
        for (std::size_t j = 0; j < N; ++j) {
            double sum = 0.0;
            for (std::size_t k = 0; k < N; ++k) {
                sum += fp[i][k] * f[j][k];
            }
            result[i][j] = sum;
        }
    }
    for (std::size_t i = 0; i < N; ++i) {
        for (std::size_t j = i + 1; j < N; ++j) {
            const double mean = 0.5 * (result[i][j] + result[j][i]);
            result[i][j] = mean;
            result[j][i] = mean;
        }
    }
    p = result;
}

Vec9 step(const GridStep& s, const Vec9& x) {
    Vec9 next = tk::multiply(s.model->transition, x);
    for (std::size_t i = 0; i < 4; ++i) {
        next[i] += s.model->inputGain[i] * s.input + s.model->slopeGain[i] * s.slope;
    }
    return next;
}

tk::Vector<5> densities(const tk::PredictionErrorConfig& config) {
    return {config.lateralVelocityDensity, config.yawRateDensity,
            config.semitrailerYawRateDensity, 0.0, config.disturbanceDensity};
}

Mat4 initialOffsetCovariance(const tk::PredictionErrorConfig& config) {
    Mat4 p{};
    p[0][0] = config.steeringOffsetStd * config.steeringOffsetStd;
    p[1][1] = config.yawRateBiasStd * config.yawRateBiasStd;
    p[2][2] = config.accelerationBiasStd * config.accelerationBiasStd;
    p[3][3] = config.lidarOffsetStd * config.lidarOffsetStd;
    return p;
}

tk::DenseMatrix priorInformation(const tk::Matrix<3, 3>& covariance) {
    tk::DenseMatrix c(3, 3);
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            c(i, j) = covariance[i][j];
        }
    }
    tk::DenseMatrix lower;
    if (!tk::choleskyFactor(c, lower)) {
        throw std::runtime_error("prior covariance is not positive definite");
    }
    return tk::choleskyInverse(lower);
}

std::vector<double> priorScale(const tk::Matrix<3, 3>& covariance) {
    return {std::sqrt(covariance[0][0]), std::sqrt(covariance[1][1]),
            std::sqrt(covariance[2][2])};
}

}  // namespace

// ---------------------------------------------------------------- grid filter

GridModel gridModel(const tk::Parameters& model, double speed, double dt,
                    const tk::Vector<5>& density) {
    auto p = model;
    p.vx = speed;
    const auto dynamic = tk::buildDynamicModel(p);
    GridModel out;
    out.a = dynamic.a;
    out.b = dynamic.b;
    tk::Matrix<7, 7> generator{};
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            generator[i][j] = dynamic.a[i][j] * dt;
        }
        generator[i][5] = dynamic.b[i] * dt;
    }
    generator[0][4] = dt;
    generator[5][6] = dt;
    const auto e = tk::matrixExponential(generator);
    out.transition = tk::identityMatrix<9>();
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            out.transition[i][j] = e[i][j];
        }
        out.transition[i][4] = e[i][4];
        out.transition[i][5] = -e[i][5];
        out.inputGain[i] = e[i][5];
        out.slopeGain[i] = e[i][6];
    }
    tk::Matrix<5, 5> f5 = tk::identityMatrix<5>();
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
            out.noise[i][j] = 0.5 * dt * (propagated + (i == j ? density[i] : 0.0));
        }
    }
    return out;
}

GridFilter::GridFilter(const tk::Parameters& vehicle, tk::PredictionErrorConfig config,
                       double lidarDelay)
    : vehicle_(vehicle),
      loads_(tk::staticAxleLoads(vehicle)),
      model_(vehicle),
      config_(std::move(config)),
      lidarDelay_(lidarDelay),
      density_(densities(config_)) {}

bool GridFilter::setCoordinates(const tk::StiffnessCoordinates& coordinates) {
    if (!tk::coordinatesAdmissible(coordinates)) {
        return false;
    }
    model_ = tk::withStiffness(vehicle_, tk::stiffnessFromCoordinates(loads_, coordinates));
    cache_.clear();
    return true;
}

const tk::Parameters& GridFilter::model() const noexcept {
    return model_;
}

const tk::PredictionErrorConfig& GridFilter::config() const noexcept {
    return config_;
}

double GridFilter::lidarDelay() const noexcept {
    return lidarDelay_;
}

const GridModel& GridFilter::modelAt(double speed, double dt) const {
    const double scheduled = std::max(speed, config_.minimumSpeed);
    const long long key = std::llround(scheduled * 100.0) * 1000 + std::llround(dt * 1.0e4);
    auto it = cache_.find(key);
    if (it == cache_.end()) {
        it = cache_.emplace(key, gridModel(model_, static_cast<double>(key / 1000) / 100.0, dt,
                                           density_)).first;
    }
    return it->second;
}

void GridFilter::accelerometerRow(const GridModel& model, double speed, double steering,
                                  Vec9& row, double& offset) const {
    const double scale = config_.accelerometerScale;
    const double arm = config_.imuLeverArm;
    row = {};
    for (std::size_t i = 0; i < 4; ++i) {
        row[i] = scale * (model.a[0][i] + arm * model.a[1][i]);
    }
    row[1] += scale * speed;
    const double feedthrough = model.b[0] + arm * model.b[1];
    row[5] = -scale * feedthrough;
    row[7] = 1.0;
    offset = scale * feedthrough * steering;
}

GridRun GridFilter::run(const tk::IdentificationSegment& segment, Vec4& offsets,
                        Mat4& offsetCovariance, bool keepCovariances) const {
    const auto& s = segment.samples;
    const std::size_t n = s.size();
    GridRun out;
    out.prior.resize(n);
    out.posterior.resize(n);
    if (keepCovariances) {
        out.priorCovariance.resize(n);
        out.posteriorCovariance.resize(n);
    }
    out.steps.resize(n > 0 ? n - 1 : 0);
    out.lidarAt.assign(n, {});
    if (n < 2) {
        return out;
    }
    const double t0 = s.front().time;
    const double dt = (s.back().time - t0) / static_cast<double>(n - 1);
    double firstArrival = 1e300;
    std::size_t firstPacket = segment.lidar.size();
    for (std::size_t i = 0; i < segment.lidar.size(); ++i) {
        const double scan = segment.lidar[i].arrivalTime - lidarDelay_;
        const long long k = std::llround((scan - t0) / dt);
        if (k < 0 || k >= static_cast<long long>(n)) {
            continue;
        }
        out.lidarAt[static_cast<std::size_t>(k)].push_back(i);
        if (segment.lidar[i].arrivalTime < firstArrival) {
            firstArrival = segment.lidar[i].arrivalTime;
            firstPacket = i;
        }
    }

    Vec9 x{};
    Mat9 p{};
    for (std::size_t i = 0; i < 4; ++i) {
        x[5 + i] = offsets[i];
        for (std::size_t j = 0; j < 4; ++j) {
            p[5 + i][5 + j] = offsetCovariance[i][j];
        }
    }
    x[1] = s.front().tractorYawRate - offsets[1];
    x[2] = x[1];
    if (firstPacket < segment.lidar.size()) {
        x[3] = segment.lidar[firstPacket].articulation - offsets[3];
    }
    p[0][0] = config_.initialLateralVelocityStd * config_.initialLateralVelocityStd;
    p[1][1] = config_.initialYawRateStd * config_.initialYawRateStd;
    p[2][2] = p[1][1];
    p[3][3] = config_.initialArticulationStd * config_.initialArticulationStd;
    p[4][4] = config_.initialDisturbanceStd * config_.initialDisturbanceStd;

    const double yawVariance = config_.yawRateNoiseStd * config_.yawRateNoiseStd;
    const double accelerationVariance =
        config_.accelerationNoiseStd * config_.accelerationNoiseStd;
    const double lidarVariance = config_.lidarNoiseStd * config_.lidarNoiseStd;
    const double timing =
        config_.lidarDelayJitterStd * config_.lidarDelayJitterStd + dt * dt / 12.0;

    const GridModel* model = &modelAt(s.front().speed, dt);
    for (std::size_t k = 0; k < n; ++k) {
        if (k > 0) {
            model = &modelAt(0.5 * (s[k - 1].speed + s[k].speed), dt);
            const GridStep stepK{model, s[k - 1].steering,
                                 (s[k].steering - s[k - 1].steering) / dt};
            out.steps[k - 1] = stepK;
            x = step(stepK, x);
            propagate(p, model->transition);
            for (std::size_t i = 0; i < 9; ++i) {
                for (std::size_t j = 0; j < 9; ++j) {
                    p[i][j] += model->noise[i][j];
                }
            }
        }
        out.prior[k] = x;
        if (keepCovariances) {
            out.priorCovariance[k] = p;
        }
        if (s[k].speed >= config_.minimumSpeed) {
            double innovation = 0.0;
            double variance = 0.0;
            Vec9 h{};
            h[1] = 1.0;
            h[6] = 1.0;
            if (scalarUpdate(x, p, h, 0.0, s[k].tractorYawRate, yawVariance, innovation,
                             variance)) {
                out.cost += innovation * innovation / variance + std::log(variance);
                ++out.measurements;
            }
            if (config_.useAccelerometer) {
                Vec9 row{};
                double offset = 0.0;
                accelerometerRow(*model, s[k].speed, s[k].steering, row, offset);
                if (scalarUpdate(x, p, row, offset, s[k].lateralAcceleration,
                                 accelerationVariance, innovation, variance)) {
                    out.cost += innovation * innovation / variance + std::log(variance);
                    ++out.measurements;
                }
            }
            for (const std::size_t i : out.lidarAt[k]) {
                Vec9 hl{};
                hl[3] = 1.0;
                hl[8] = 1.0;
                const double rate = x[1] - x[2];
                if (scalarUpdate(x, p, hl, 0.0, segment.lidar[i].articulation,
                                 lidarVariance + rate * rate * timing, innovation, variance)) {
                    out.cost += innovation * innovation / variance + std::log(variance);
                    ++out.measurements;
                }
            }
        }
        out.posterior[k] = x;
        if (keepCovariances) {
            out.posteriorCovariance[k] = p;
        }
    }
    for (std::size_t i = 0; i < 4; ++i) {
        offsets[i] = x[5 + i];
        for (std::size_t j = 0; j < 4; ++j) {
            offsetCovariance[i][j] = p[5 + i][5 + j];
        }
    }
    return out;
}

std::vector<Vec9> smooth(const GridRun& run) {
    const std::size_t n = run.posterior.size();
    std::vector<Vec9> smoothed(n);
    if (n == 0 || run.priorCovariance.size() != n) {
        return smoothed;
    }
    smoothed[n - 1] = run.posterior[n - 1];
    tk::DenseMatrix prior(9, 9);
    tk::DenseMatrix lower;
    for (std::size_t k = n - 1; k-- > 0;) {
        const auto& next = run.priorCovariance[k + 1];
        for (std::size_t i = 0; i < 9; ++i) {
            for (std::size_t j = 0; j < 9; ++j) {
                prior(i, j) = next[i][j];
            }
        }
        double jitter = 0.0;
        while (!tk::choleskyFactor(prior, lower)) {
            jitter = jitter == 0.0 ? 1e-14 : 10.0 * jitter;
            for (std::size_t i = 0; i < 9; ++i) {
                prior(i, i) = next[i][i] + jitter;
            }
            if (jitter > 1e-6) {
                throw std::runtime_error("smoother: singular prior covariance");
            }
        }
        std::vector<double> difference(9);
        for (std::size_t i = 0; i < 9; ++i) {
            difference[i] = smoothed[k + 1][i] - run.prior[k + 1][i];
        }
        const auto y = tk::choleskySolve(lower, difference);
        // x_s(k) = x(k|k) + P(k|k) F^T P(k+1|k)^-1 (x_s(k+1) - x(k+1|k))
        const auto& f = run.steps[k].model->transition;
        Vec9 fty{};
        for (std::size_t i = 0; i < 9; ++i) {
            for (std::size_t j = 0; j < 9; ++j) {
                fty[i] += f[j][i] * y[j];
            }
        }
        const auto& pk = run.posteriorCovariance[k];
        for (std::size_t i = 0; i < 9; ++i) {
            double correction = 0.0;
            for (std::size_t j = 0; j < 9; ++j) {
                correction += pk[i][j] * fty[j];
            }
            smoothed[k][i] = run.posterior[k][i] + correction;
        }
    }
    return smoothed;
}

// ------------------------------------------------- multi-step prediction error

// The library criterion of stage E, run on its own from the regression start
// at a given delay (docs/5, appendix B.5).
SchemeResult multiStepScheme(const Context& context, double horizon) {
    const auto clock = std::chrono::steady_clock::now();
    tk::MultiStepConfig config;
    config.horizon = horizon;
    const tk::MultiStepProblem problem(context.vehicle, context.segments, context.prediction,
                                       config, context.nominalDelay);
    std::size_t evaluations = 0;
    const tk::ResidualFunction residuals = [&](const std::vector<double>& t) {
        ++evaluations;
        return problem.evaluate({t[0], t[1], t[2]}, true);
    };
    tk::ScoringOptions options;
    options.scale = priorScale(context.prior.coordinateCovariance);
    const std::vector<double> mean{context.prior.coordinates.understeerGradient,
                                   context.prior.coordinates.articulationGradient,
                                   context.prior.coordinates.slipLevel};
    const auto solved = tk::fisherScoring(
        residuals,
        {context.start.understeerGradient, context.start.articulationGradient,
         context.start.slipLevel},
        mean, priorInformation(context.prior.coordinateCovariance), options);
    auto result = finish(context, "MS", "multi-step prediction error alone (2 s)",
                         {solved.parameters[0], solved.parameters[1], solved.parameters[2]});
    result.lidarDelay = context.nominalDelay;
    result.evaluations = evaluations;
    result.seconds = secondsSince(clock);
    result.note = "windows " + std::to_string(problem.windows()) + ", iterations " +
                  std::to_string(solved.iterations);
    return result;
}
// ---------------------------------------------------- augmented (joint) EKF

SchemeResult augmentedEkfScheme(const Context& context) {
    const auto clock = std::chrono::steady_clock::now();
    using Vec12 = tk::Vector<12>;
    using Mat12 = tk::Matrix<12, 12>;
    const auto& config = context.prediction;
    const auto density = densities(config);
    const auto scale = priorScale(context.prior.coordinateCovariance);

    Vec12 z{};
    Mat12 p{};
    z[9] = context.start.understeerGradient;
    z[10] = context.start.articulationGradient;
    z[11] = context.start.slipLevel;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            p[9 + i][9 + j] = context.prior.coordinateCovariance[i][j];
        }
    }
    const auto offsetCovariance = initialOffsetCovariance(config);
    for (std::size_t i = 0; i < 4; ++i) {
        z[5 + i] = config.initialOffsets[i];
        for (std::size_t j = 0; j < 4; ++j) {
            p[5 + i][5 + j] = offsetCovariance[i][j];
        }
    }
    const double yawVariance = config.yawRateNoiseStd * config.yawRateNoiseStd;
    const double accelerationVariance =
        config.accelerationNoiseStd * config.accelerationNoiseStd;
    const double lidarVariance = config.lidarNoiseStd * config.lidarNoiseStd;
    const double tau = context.nominalDelay;

    const auto modelFor = [&](const Vec12& state, std::size_t perturbed, double speed,
                              double dt, GridModel& out) {
        tk::StiffnessCoordinates c{state[9], state[10], state[11]};
        if (perturbed < 3) {
            (perturbed == 0 ? c.understeerGradient
                            : perturbed == 1 ? c.articulationGradient : c.slipLevel) +=
                1.0e-3 * scale[perturbed];
        }
        if (!tk::coordinatesAdmissible(c)) {
            return false;
        }
        const auto model = tk::withStiffness(
            context.vehicle, tk::stiffnessFromCoordinates(context.loads, c));
        out = gridModel(model, std::max(speed, config.minimumSpeed), dt, density);
        return true;
    };
    const auto accelerometer = [&](const GridModel& m, double speed, double steering,
                                   const Vec12& state) {
        const double s = config.accelerometerScale;
        const double arm = config.imuLeverArm;
        double f = 0.0;
        for (std::size_t i = 0; i < 4; ++i) {
            f += (m.a[0][i] + arm * m.a[1][i]) * state[i];
        }
        f += speed * state[1];
        f += (m.b[0] + arm * m.b[1]) * (steering - state[5]);
        return s * f + state[7];
    };

    std::size_t updates = 0;
    bool failed = false;
    for (const auto& segment : context.segments) {
        const auto& s = segment.samples;
        const std::size_t n = s.size();
        if (n < 2) {
            continue;
        }
        const double t0 = s.front().time;
        const double dt = (s.back().time - t0) / static_cast<double>(n - 1);
        std::vector<std::vector<std::size_t>> lidarAt(n);
        double firstArrival = 1e300;
        std::size_t firstPacket = segment.lidar.size();
        for (std::size_t i = 0; i < segment.lidar.size(); ++i) {
            const long long k =
                std::llround((segment.lidar[i].arrivalTime - tau - t0) / dt);
            if (k >= 0 && k < static_cast<long long>(n)) {
                lidarAt[static_cast<std::size_t>(k)].push_back(i);
                if (segment.lidar[i].arrivalTime < firstArrival) {
                    firstArrival = segment.lidar[i].arrivalTime;
                    firstPacket = i;
                }
            }
        }
        // Restart the vehicle states; offsets and parameters carry over.
        for (std::size_t i = 0; i < 5; ++i) {
            for (std::size_t j = 0; j < 12; ++j) {
                p[i][j] = 0.0;
                p[j][i] = 0.0;
            }
            z[i] = 0.0;
        }
        z[1] = s.front().tractorYawRate - z[6];
        z[2] = z[1];
        if (firstPacket < segment.lidar.size()) {
            z[3] = segment.lidar[firstPacket].articulation - z[8];
        }
        p[0][0] = config.initialLateralVelocityStd * config.initialLateralVelocityStd;
        p[1][1] = config.initialYawRateStd * config.initialYawRateStd;
        p[2][2] = p[1][1];
        p[3][3] = config.initialArticulationStd * config.initialArticulationStd;
        p[4][4] = config.initialDisturbanceStd * config.initialDisturbanceStd;

        GridModel nominal;
        std::array<GridModel, 3> shifted;
        if (!modelFor(z, 3, s.front().speed, dt, nominal)) {
            failed = true;
            break;
        }
        for (std::size_t j = 0; j < 3; ++j) {
            modelFor(z, j, s.front().speed, dt, shifted[j]);
        }
        for (std::size_t k = 0; k < n && !failed; ++k) {
            if (k > 0) {
                const double speed = 0.5 * (s[k - 1].speed + s[k].speed);
                if (!modelFor(z, 3, speed, dt, nominal)) {
                    failed = true;
                    break;
                }
                const double u = s[k - 1].steering;
                const double slope = (s[k].steering - s[k - 1].steering) / dt;
                const auto propagateState = [&](const GridModel& m) {
                    Vec9 x{};
                    for (std::size_t i = 0; i < 9; ++i) {
                        x[i] = z[i];
                    }
                    Vec9 next = tk::multiply(m.transition, x);
                    for (std::size_t i = 0; i < 4; ++i) {
                        next[i] += m.inputGain[i] * u + m.slopeGain[i] * slope;
                    }
                    return next;
                };
                const Vec9 next = propagateState(nominal);
                Mat12 f = tk::identityMatrix<12>();
                for (std::size_t i = 0; i < 9; ++i) {
                    for (std::size_t j = 0; j < 9; ++j) {
                        f[i][j] = nominal.transition[i][j];
                    }
                }
                for (std::size_t j = 0; j < 3; ++j) {
                    if (!modelFor(z, j, speed, dt, shifted[j])) {
                        shifted[j] = nominal;
                        continue;
                    }
                    const Vec9 moved = propagateState(shifted[j]);
                    for (std::size_t i = 0; i < 9; ++i) {
                        f[i][9 + j] = (moved[i] - next[i]) / (1.0e-3 * scale[j]);
                    }
                }
                for (std::size_t i = 0; i < 9; ++i) {
                    z[i] = next[i];
                }
                propagate(p, f);
                for (std::size_t i = 0; i < 9; ++i) {
                    for (std::size_t j = 0; j < 9; ++j) {
                        p[i][j] += nominal.noise[i][j];
                    }
                }
            }
            if (s[k].speed < config.minimumSpeed) {
                continue;
            }
            double innovation = 0.0;
            double variance = 0.0;
            Vec12 h{};
            h[1] = 1.0;
            h[6] = 1.0;
            if (scalarUpdate(z, p, h, 0.0, s[k].tractorYawRate, yawVariance, innovation,
                             variance)) {
                ++updates;
            }
            if (config.useAccelerometer) {
                const double predicted = accelerometer(nominal, s[k].speed, s[k].steering, z);
                Vec12 row{};
                const double sc = config.accelerometerScale;
                const double arm = config.imuLeverArm;
                for (std::size_t i = 0; i < 4; ++i) {
                    row[i] = sc * (nominal.a[0][i] + arm * nominal.a[1][i]);
                }
                row[1] += sc * s[k].speed;
                row[5] = -sc * (nominal.b[0] + arm * nominal.b[1]);
                row[7] = 1.0;
                for (std::size_t j = 0; j < 3; ++j) {
                    row[9 + j] = (accelerometer(shifted[j], s[k].speed, s[k].steering, z) -
                                  predicted) /
                                 (1.0e-3 * scale[j]);
                }
                double linear = 0.0;
                for (std::size_t i = 0; i < 12; ++i) {
                    linear += row[i] * z[i];
                }
                if (scalarUpdate(z, p, row, predicted - linear, s[k].lateralAcceleration,
                                 accelerationVariance, innovation, variance)) {
                    ++updates;
                }
            }
            for (const std::size_t i : lidarAt[k]) {
                Vec12 hl{};
                hl[3] = 1.0;
                hl[8] = 1.0;
                const double rate = z[1] - z[2];
                const double timing = config.lidarDelayJitterStd * config.lidarDelayJitterStd +
                                      dt * dt / 12.0;
                if (scalarUpdate(z, p, hl, 0.0, segment.lidar[i].articulation,
                                 lidarVariance + rate * rate * timing, innovation, variance)) {
                    ++updates;
                }
            }
        }
        if (failed) {
            break;
        }
    }
    SchemeResult result;
    if (failed) {
        result.id = "EKF";
        result.name = "augmented-state EKF";
        result.note = "left the admissible region";
    } else {
        result = finish(context, "EKF", "augmented-state EKF", {z[9], z[10], z[11]});
        result.note = "updates " + std::to_string(updates);
    }
    result.lidarDelay = tau;
    result.seconds = secondsSince(clock);
    return result;
}

// ------------------------------------ smoother / regression alternation (EM)

SchemeResult alternatingScheme(const Context& context, int iterations) {
    const auto clock = std::chrono::steady_clock::now();
    const auto& v = context.vehicle;
    const double l2 = v.a2 + v.b2;
    const double g1 = v.tractorRearGroupRadius;
    const double g2 = v.semitrailerGroupRadius;
    const double m11 = v.m1 + v.m2;
    const double m12 = -v.m2 * v.d1;
    const double m13 = -v.m2 * v.a2;
    const double m22 = v.iz1 + v.m2 * v.d1 * v.d1;
    const double m23 = v.m2 * v.d1 * v.a2;
    const double m33 = v.iz2 + v.m2 * v.a2 * v.a2;
    // Rows are normalized to accelerations so that they weigh comparably.
    const double rowScale[3] = {m11, m22, m33};

    tk::StiffnessCoordinates theta = context.start;
    GridFilter filter(context.vehicle, context.prediction, context.nominalDelay);
    const auto& config = filter.config();
    int done = 0;
    for (int iteration = 0; iteration < iterations; ++iteration) {
        if (!filter.setCoordinates(theta)) {
            break;
        }
        double normal[3][3] = {};
        double rhs[3] = {};
        Vec4 offsets = config.initialOffsets;
        Mat4 offsetCovariance = initialOffsetCovariance(config);
        for (const auto& segment : context.segments) {
            const auto run = filter.run(segment, offsets, offsetCovariance, true);
            const auto xs = smooth(run);
            const auto& s = segment.samples;
            const std::size_t n = s.size();
            if (n < 3) {
                continue;
            }
            const double dt = (s.back().time - s.front().time) / static_cast<double>(n - 1);
            for (std::size_t k = 1; k + 1 < n; ++k) {
                const double u = s[k].speed;
                if (u < 8.0) {
                    continue;
                }
                const auto& x = xs[k];
                const double r1 = x[1];
                const double r2 = x[2];
                const double r1dot = (xs[k + 1][1] - xs[k - 1][1]) / (2.0 * dt);
                const double r2dot = (xs[k + 1][2] - xs[k - 1][2]) / (2.0 * dt);
                // Accelerometer: f = vdot - d + U r1 + arm r1dot, so vdot - d is measured.
                const double force =
                    (s[k].lateralAcceleration - x[7]) / config.accelerometerScale -
                    config.imuLeverArm * r1dot;
                const double vdot = force - u * r1;
                const double lhs[3] = {
                    m11 * vdot + m12 * r1dot + m13 * r2dot + u * r1 * m11,
                    m12 * vdot + m22 * r1dot + m23 * r2dot - u * r1 * v.m2 * v.d1,
                    m13 * vdot + m23 * r1dot + m33 * r2dot - u * r1 * v.m2 * v.a2};
                const double alpha1f = (s[k].steering - x[5]) - (x[0] + v.a1 * r1) / u;
                const double alpha1r = -(x[0] - v.b1 * r1) / u;
                const double alpha2r = -(x[0] - v.d1 * r1 - l2 * r2 + u * x[3]) / u;
                const double phi[3][3] = {
                    {alpha1f, alpha1r, alpha2r},
                    {v.a1 * alpha1f, -(v.b1 * alpha1r + g1 * g1 * r1 / u), -v.d1 * alpha2r},
                    {0.0, 0.0, -(l2 * alpha2r + g2 * g2 * r2 / u)}};
                for (int row = 0; row < 3; ++row) {
                    const double w = 1.0 / (rowScale[row] * rowScale[row]);
                    for (int i = 0; i < 3; ++i) {
                        rhs[i] += w * phi[row][i] * lhs[row];
                        for (int j = 0; j < 3; ++j) {
                            normal[i][j] += w * phi[row][i] * phi[row][j];
                        }
                    }
                }
            }
        }
        tk::DenseMatrix a(3, 3);
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                a(static_cast<std::size_t>(i), static_cast<std::size_t>(j)) = normal[i][j];
            }
        }
        tk::DenseMatrix lower;
        if (!tk::choleskyFactor(a, lower)) {
            break;
        }
        const auto c = tk::choleskySolve(lower, {rhs[0], rhs[1], rhs[2]});
        if (!(c[0] > 0.0) || !(c[1] > 0.0) || !(c[2] > 0.0)) {
            break;
        }
        const auto next = tk::coordinatesFromStiffness(context.loads, {c[0], c[1], c[2]});
        const double change = std::abs(next.understeerGradient - theta.understeerGradient) +
                              std::abs(next.articulationGradient - theta.articulationGradient) +
                              std::abs(next.slipLevel - theta.slipLevel);
        theta = next;
        done = iteration + 1;
        if (change < 1.0e-4 * theta.slipLevel) {
            break;
        }
    }
    auto result = finish(context, "EM", "smoother / regression alternation (EM)", theta);
    result.lidarDelay = context.nominalDelay;
    result.evaluations = static_cast<std::size_t>(done);
    result.seconds = secondsSince(clock);
    result.note = "iterations " + std::to_string(done);
    return result;
}

}  // namespace stiffness_study::schemes
