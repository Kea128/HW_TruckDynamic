#include "schemes.hpp"

#include "campaign.hpp"

#include "truck_model/dense_linear_algebra.hpp"
#include "truck_model/deterministic_random.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace stiffness_study::schemes {
namespace {

namespace tk = truck_model;

double secondsSince(const std::chrono::steady_clock::time_point& start) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

// Prior of (K1, K2, l, tau): tyre prior of scheme A and the study's delay prior.
struct FullPrior {
    std::vector<double> mean;
    tk::DenseMatrix covariance{4, 4};
    tk::DenseMatrix information{4, 4};
    std::vector<double> scale;
};

FullPrior fullPrior(const Context& context) {
    FullPrior out;
    const auto& prior = context.prior;
    out.mean = {prior.coordinates.understeerGradient, prior.coordinates.articulationGradient,
                prior.coordinates.slipLevel, context.calibration.lidarDelay};
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            out.covariance(i, j) = prior.coordinateCovariance[i][j];
        }
    }
    const double sd = context.calibration.lidarDelayPriorStd;
    out.covariance(3, 3) = sd * sd;
    tk::DenseMatrix lower;
    if (!tk::choleskyFactor(out.covariance, lower)) {
        throw std::runtime_error("prior covariance is not positive definite");
    }
    out.information = tk::choleskyInverse(lower);
    for (std::size_t i = 0; i < 4; ++i) {
        out.scale.push_back(std::sqrt(out.covariance(i, i)));
    }
    return out;
}

double priorTerm(const FullPrior& prior, const std::vector<double>& t) {
    double sum = 0.0;
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            sum += (t[i] - prior.mean[i]) * prior.information(i, j) * (t[j] - prior.mean[j]);
        }
    }
    return sum;
}

tk::StiffnessCoordinates coordinatesOf(const std::vector<double>& t) {
    return {t[0], t[1], t[2]};
}

// Multiple shooting: consecutive windows of about `length` seconds, each with
// free initial states; the offsets stay shared through the problem.
std::vector<tk::IdentificationSegment> splitWindows(
    const std::vector<tk::IdentificationSegment>& segments, double length) {
    std::vector<tk::IdentificationSegment> windows;
    for (const auto& segment : segments) {
        const double t0 = segment.samples.front().time;
        const double t1 = segment.samples.back().time;
        const auto count = std::max<long>(1, static_cast<long>(std::floor((t1 - t0) / length)));
        const double width = (t1 - t0) / static_cast<double>(count);
        for (long w = 0; w < count; ++w) {
            const double start = t0 + width * static_cast<double>(w);
            const double end = w + 1 == count ? t1 + 1e-9 : start + width;
            tk::IdentificationSegment window;
            window.label = segment.label;
            for (const auto& sample : segment.samples) {
                if (sample.time >= start - 1e-9 && sample.time < end) {
                    window.samples.push_back(sample);
                }
            }
            for (const auto& packet : segment.lidar) {
                if (packet.arrivalTime >= start && packet.arrivalTime < end + 0.6) {
                    window.lidar.push_back(packet);
                }
            }
            if (window.samples.size() > 10) {
                windows.push_back(std::move(window));
            }
        }
    }
    return windows;
}

std::vector<double> swarmLower(const Context& context, const FullPrior& prior) {
    const std::vector<double> start{context.start.understeerGradient,
                                    context.start.articulationGradient, context.start.slipLevel};
    std::vector<double> lower(4);
    for (std::size_t i = 0; i < 3; ++i) {
        lower[i] = std::min(prior.mean[i] - 3.0 * prior.scale[i], start[i] - 0.5 * prior.scale[i]);
    }
    lower[3] = 0.02;
    return lower;
}

std::vector<double> swarmUpper(const Context& context, const FullPrior& prior) {
    const std::vector<double> start{context.start.understeerGradient,
                                    context.start.articulationGradient, context.start.slipLevel};
    std::vector<double> upper(4);
    for (std::size_t i = 0; i < 3; ++i) {
        upper[i] = std::max(prior.mean[i] + 3.0 * prior.scale[i], start[i] + 0.5 * prior.scale[i]);
    }
    upper[3] = 0.58;
    return upper;
}

}  // namespace

Context makeContext(const tk::Parameters& vehicle,
                    const std::vector<tk::IdentificationSegment>& segments,
                    const std::vector<double>& segmentSpeed,
                    const std::vector<std::string>& segmentKind, const SensorConfig& sensors,
                    double gyroBias) {
    Context c;
    c.vehicle = vehicle;
    c.loads = tk::staticAxleLoads(vehicle);
    c.segments = segments;
    c.segmentSpeed = segmentSpeed;
    c.segmentKind = segmentKind;
    c.sensors = sensors;
    c.gyroBias = gyroBias;
    std::vector<std::size_t> swarm;
    for (std::size_t i = 0; i < segments.size(); ++i) {
        if (std::abs(segmentSpeed[i] - 15.0) < 0.5 &&
            (segmentKind[i] == "sine steer" || segmentKind[i] == "pseudo-random steer")) {
            swarm.push_back(i);
        }
    }
    c.calibration = studyCalibrationConfig(sensors, gyroBias, swarm);
    c.prior = tk::buildStiffnessPrior(vehicle, c.calibration.prior);

    // Scheme B with the accelerometer calibrated first, as the library does.
    auto gradientConfig = c.calibration.gradient;
    gradientConfig.lidarDelay = c.calibration.lidarDelay;
    const auto reference = tk::withStiffness(vehicle, c.prior.stiffness);
    c.gradients = tk::SteadyStateGradientEstimator::fit(reference, segments, gradientConfig);
    if (c.gradients.accelerometer.valid && c.gradients.accelerometer.gradient > 0.0) {
        c.accelerometerScale = c.gradients.accelerometer.gradient;
        c.accelerometerBias = c.gradients.accelerometer.offset;
        gradientConfig.accelerometerScale = c.accelerometerScale;
        gradientConfig.accelerometerBias = c.accelerometerBias;
        const auto accelerometer = c.gradients.accelerometer;
        c.gradients = tk::SteadyStateGradientEstimator::fit(reference, segments, gradientConfig);
        c.gradients.accelerometer = accelerometer;
    }
    c.start = c.prior.coordinates;
    if (c.gradients.steering.valid) {
        c.start.understeerGradient = c.gradients.steering.gradient;
    }
    if (c.gradients.articulation.valid) {
        c.start.articulationGradient = c.gradients.articulation.gradient;
    }
    if (!tk::coordinatesAdmissible(c.start)) {
        c.start = c.prior.coordinates;
    }
    c.prediction = c.calibration.prediction;
    c.prediction.accelerometerScale = c.accelerometerScale;
    c.prediction.initialOffsets[1] = gyroBias;
    c.prediction.initialOffsets[2] = c.accelerometerBias;
    if (c.gradients.steering.valid) {
        c.prediction.initialOffsets[0] = c.gradients.steering.offset;
    }
    if (c.gradients.articulation.valid) {
        c.prediction.initialOffsets[3] = c.gradients.articulation.offset;
    }
    return c;
}

SchemeResult finish(const Context& context, std::string id, std::string name,
                    const tk::StiffnessCoordinates& coordinates) {
    SchemeResult result;
    result.id = std::move(id);
    result.name = std::move(name);
    result.coordinates = coordinates;
    result.valid = tk::coordinatesAdmissible(coordinates);
    if (result.valid) {
        result.stiffness = tk::stiffnessFromCoordinates(context.loads, coordinates);
    }
    return result;
}

SchemeResult priorScheme(const Context& context) {
    auto result = finish(context, "A", "physical prior", context.prior.coordinates);
    result.note = "tyre data and axle loads only";
    return result;
}

SchemeResult regressionScheme(const Context& context) {
    auto result = finish(context, "B", "steady-state regression + prior level", context.start);
    result.note = "K1, K2 from quasi-steady records, l from the prior";
    return result;
}

std::vector<SchemeResult> outputErrorSchemes(const Context& context, std::size_t iterations) {
    const auto clock = std::chrono::steady_clock::now();
    auto config = context.prediction;
    config.lateralVelocityDensity = 0.0;
    config.yawRateDensity = 0.0;
    config.semitrailerYawRateDensity = 0.0;
    config.disturbanceDensity = 0.0;
    const tk::PredictionErrorProblem problem(context.vehicle, splitWindows(context.segments, 10.0),
                                             config);
    const auto prior = fullPrior(context);
    std::size_t evaluations = 0;
    const auto outputError = [&](const std::vector<double>& t) {
        ++evaluations;
        const auto e = problem.evaluate(coordinatesOf(t), t[3]);
        return e.valid ? e.sumSquares : std::numeric_limits<double>::infinity();
    };
    tk::SwarmOptions swarmOptions;
    swarmOptions.iterations = iterations;
    const std::vector<double> seed{context.start.understeerGradient,
                                   context.start.articulationGradient, context.start.slipLevel,
                                   context.calibration.lidarDelay};
    const auto swarm = tk::particleSwarm(outputError, swarmLower(context, prior),
                                         swarmUpper(context, prior), swarmOptions, &seed);
    std::vector<SchemeResult> results;
    auto plain = finish(context, "OE-PSO", "output error + PSO (user's proposal)",
                        coordinatesOf(swarm.best));
    plain.lidarDelay = swarm.best[3];
    plain.evaluations = evaluations;
    plain.seconds = secondsSince(clock);
    plain.note = "swarm iterations " + std::to_string(swarm.iterations);
    results.push_back(plain);

    tk::ScoringOptions options;
    options.scale = prior.scale;
    options.lower = {-1e300, -1e300, -1e300, config.delayLower};
    options.upper = {1e300, 1e300, 1e300, config.delayUpper};
    const tk::ResidualFunction residuals = [&](const std::vector<double>& t) {
        ++evaluations;
        return problem.evaluate(coordinatesOf(t), t[3], true);
    };
    const auto solved =
        tk::fisherScoring(residuals, swarm.best, prior.mean, prior.information, options);
    auto refined = finish(context, "OE-PSO-LM", "output error + PSO + scoring",
                          coordinatesOf(solved.parameters));
    refined.lidarDelay = solved.parameters[3];
    refined.evaluations = evaluations;
    refined.seconds = secondsSince(clock);
    refined.note = "scoring iterations " + std::to_string(solved.iterations);
    results.push_back(refined);
    return results;
}

SchemeResult predictionErrorScheme(const Context& context, bool steadyStatePrior,
                                   bool multiStep, tk::CalibrationResult* full) {
    const auto clock = std::chrono::steady_clock::now();
    auto config = context.calibration;
    config.steadyStatePrior = steadyStatePrior;
    // Strong form: the regression's own standard deviation, no floor.
    config.steadyStatePriorInflation = 1.0;
    config.steadyStatePriorFloor = 1.0e-7;
    config.multiStepRefinement = multiStep;
    const auto calibration = tk::calibrateCorneringStiffness(context.vehicle, context.segments,
                                                             config);
    auto result = multiStep
                      ? finish(context, "PEM+MS", "PEM + multi-step refinement (A+B+C+D+E)",
                               calibration.coordinates)
                      : steadyStatePrior
                            ? finish(context, "PEM-SS", "PEM with steady-state prior",
                                     calibration.coordinates)
                            : finish(context, "PEM", "prediction error (A+B+C+D)",
                                     calibration.coordinates);
    result.lidarDelay = calibration.lidarDelay;
    result.evaluations = calibration.evaluations + calibration.swarmEvaluations;
    result.seconds = secondsSince(clock);
    result.note = "scoring iterations " + std::to_string(calibration.iterations);
    if (full != nullptr) {
        *full = calibration;
    }
    return result;
}

SchemeResult particleScheme(const Context& context, std::size_t particles) {
    const auto clock = std::chrono::steady_clock::now();
    const auto prior = fullPrior(context);
    // Sequential updates over 10 s windows, so that each importance step is
    // mild enough for the kernel move to keep the cloud diverse.
    const auto windows = splitWindows(context.segments, 10.0);
    std::vector<tk::PredictionErrorProblem> problems;
    problems.reserve(windows.size());
    for (const auto& window : windows) {
        problems.emplace_back(context.vehicle, std::vector<tk::IdentificationSegment>{window},
                              context.prediction);
    }
    tk::DeterministicRandom random(4242);
    // Initial cloud: the prior covariance around the regression start.
    tk::DenseMatrix lower;
    if (!tk::choleskyFactor(prior.covariance, lower)) {
        throw std::runtime_error("particle prior");
    }
    const std::vector<double> centre{context.start.understeerGradient,
                                     context.start.articulationGradient, context.start.slipLevel,
                                     context.calibration.lidarDelay};
    const auto admissible = [](const std::vector<double>& x) {
        return tk::coordinatesAdmissible(coordinatesOf(x)) && x[3] >= 0.02 && x[3] <= 0.58;
    };
    const auto draw = [&](const std::vector<double>& mean, const tk::DenseMatrix& factor,
                          double spread) {
        for (int attempt = 0; attempt < 100; ++attempt) {
            std::vector<double> z(4);
            for (auto& value : z) {
                value = random.normal();
            }
            std::vector<double> x(mean);
            for (std::size_t i = 0; i < 4; ++i) {
                for (std::size_t j = 0; j <= i; ++j) {
                    x[i] += spread * factor(i, j) * z[j];
                }
            }
            if (admissible(x)) {
                return x;
            }
        }
        return mean;
    };
    std::vector<std::vector<double>> cloud(particles);
    for (auto& particle : cloud) {
        particle = draw(centre, lower, 1.0);
    }
    std::vector<double> logWeight(particles, 0.0);
    std::size_t evaluations = 0;
    std::size_t resamplings = 0;
    const double shrink = 0.98;
    for (const auto& problem : problems) {
        for (std::size_t i = 0; i < particles; ++i) {
            const auto e = problem.evaluate(coordinatesOf(cloud[i]), cloud[i][3]);
            ++evaluations;
            logWeight[i] += e.valid ? -0.5 * e.cost : -std::numeric_limits<double>::infinity();
        }
        const double top = *std::max_element(logWeight.begin(), logWeight.end());
        std::vector<double> weight(particles);
        double total = 0.0;
        for (std::size_t i = 0; i < particles; ++i) {
            weight[i] = std::exp(logWeight[i] - top);
            total += weight[i];
        }
        double sumSquares = 0.0;
        for (auto& w : weight) {
            w /= total;
            sumSquares += w * w;
        }
        if (1.0 / sumSquares >= 0.5 * static_cast<double>(particles)) {
            continue;
        }
        // Systematic resampling, then the Liu-West kernel move.
        std::vector<double> mean(4, 0.0);
        for (std::size_t i = 0; i < particles; ++i) {
            for (std::size_t d = 0; d < 4; ++d) {
                mean[d] += weight[i] * cloud[i][d];
            }
        }
        tk::DenseMatrix spread(4, 4);
        for (std::size_t i = 0; i < particles; ++i) {
            for (std::size_t a = 0; a < 4; ++a) {
                for (std::size_t b = 0; b < 4; ++b) {
                    spread(a, b) += weight[i] * (cloud[i][a] - mean[a]) * (cloud[i][b] - mean[b]);
                }
            }
        }
        for (std::size_t d = 0; d < 4; ++d) {
            spread(d, d) += 1e-12 * prior.scale[d] * prior.scale[d];
        }
        tk::DenseMatrix factor;
        if (!tk::choleskyFactor(spread, factor)) {
            continue;
        }
        std::vector<std::vector<double>> next(particles);
        const double u0 = random.uniform() / static_cast<double>(particles);
        double cumulative = weight[0];
        std::size_t source = 0;
        for (std::size_t i = 0; i < particles; ++i) {
            const double target = u0 + static_cast<double>(i) / static_cast<double>(particles);
            while (cumulative < target && source + 1 < particles) {
                cumulative += weight[++source];
            }
            std::vector<double> shrunk(4);
            for (std::size_t d = 0; d < 4; ++d) {
                shrunk[d] = shrink * cloud[source][d] + (1.0 - shrink) * mean[d];
            }
            next[i] = draw(shrunk, factor, std::sqrt(1.0 - shrink * shrink));
        }
        cloud = std::move(next);
        std::fill(logWeight.begin(), logWeight.end(), 0.0);
        ++resamplings;
    }
    const double top = *std::max_element(logWeight.begin(), logWeight.end());
    std::vector<double> estimate(4, 0.0);
    double total = 0.0;
    for (std::size_t i = 0; i < particles; ++i) {
        const double w = std::exp(logWeight[i] - top);
        total += w;
        for (std::size_t d = 0; d < 4; ++d) {
            estimate[d] += w * cloud[i][d];
        }
    }
    for (auto& value : estimate) {
        value /= total;
    }
    auto result = finish(context, "PF", "parameter particle filter (marginalized)",
                         coordinatesOf(estimate));
    result.lidarDelay = estimate[3];
    result.evaluations = evaluations;
    result.seconds = secondsSince(clock);
    result.note = std::to_string(particles) + " particles, " + std::to_string(resamplings) +
                  " resamplings";
    return result;
}

SchemeResult mcmcScheme(const Context& context, const tk::CalibrationResult& map,
                        std::size_t iterations) {
    const auto clock = std::chrono::steady_clock::now();
    const auto prior = fullPrior(context);
    const tk::PredictionErrorProblem problem(context.vehicle, context.segments,
                                             context.prediction);
    std::size_t evaluations = 0;
    const auto logTarget = [&](const std::vector<double>& t) {
        if (!(t[3] >= 0.0) || !(t[3] <= 0.6)) {
            return -std::numeric_limits<double>::infinity();
        }
        ++evaluations;
        const auto e = problem.evaluate(coordinatesOf(t), t[3]);
        return e.valid ? -0.5 * (e.cost + priorTerm(prior, t))
                       : -std::numeric_limits<double>::infinity();
    };
    std::vector<double> x{map.coordinates.understeerGradient, map.coordinates.articulationGradient,
                          map.coordinates.slipLevel, map.lidarDelay};
    tk::DenseMatrix proposal(4, 4);
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            proposal(i, j) = map.coordinateCovariance[i][j];
        }
    }
    proposal(3, 3) = std::max(map.lidarDelayStd * map.lidarDelayStd, 1e-6);
    const double scaling = 2.38 * 2.38 / 4.0;
    tk::DeterministicRandom random(97);
    double current = logTarget(x);
    std::vector<std::vector<double>> chain;
    std::size_t accepted = 0;
    tk::DenseMatrix factor;
    const auto refactor = [&](const tk::DenseMatrix& covariance) {
        tk::DenseMatrix scaled(4, 4);
        for (std::size_t i = 0; i < 4; ++i) {
            for (std::size_t j = 0; j < 4; ++j) {
                scaled(i, j) = scaling * covariance(i, j);
            }
            scaled(i, i) += 1e-14;
        }
        if (!tk::choleskyFactor(scaled, factor)) {
            throw std::runtime_error("mcmc proposal");
        }
    };
    refactor(proposal);
    for (std::size_t it = 0; it < iterations; ++it) {
        if (it == 200 || (it > 200 && it % 200 == 0)) {
            // Adaptive Metropolis: empirical covariance of the chain so far.
            std::vector<double> mean(4, 0.0);
            for (const auto& s : chain) {
                for (std::size_t d = 0; d < 4; ++d) {
                    mean[d] += s[d];
                }
            }
            for (auto& m : mean) {
                m /= static_cast<double>(chain.size());
            }
            tk::DenseMatrix empirical(4, 4);
            for (const auto& s : chain) {
                for (std::size_t a = 0; a < 4; ++a) {
                    for (std::size_t b = 0; b < 4; ++b) {
                        empirical(a, b) += (s[a] - mean[a]) * (s[b] - mean[b]);
                    }
                }
            }
            for (std::size_t a = 0; a < 4; ++a) {
                for (std::size_t b = 0; b < 4; ++b) {
                    empirical(a, b) /= static_cast<double>(chain.size() - 1);
                }
                empirical(a, a) += 1e-6 * proposal(a, a);
            }
            refactor(empirical);
        }
        std::vector<double> z(4);
        for (auto& value : z) {
            value = random.normal();
        }
        std::vector<double> candidate(x);
        for (std::size_t i = 0; i < 4; ++i) {
            for (std::size_t j = 0; j <= i; ++j) {
                candidate[i] += factor(i, j) * z[j];
            }
        }
        const double next = logTarget(candidate);
        if (std::log(std::max(random.uniform(), 1e-300)) < next - current) {
            x = candidate;
            current = next;
            ++accepted;
        }
        chain.push_back(x);
    }
    const std::size_t burn = chain.size() / 5;
    std::vector<double> mean(4, 0.0);
    std::vector<double> squares(4, 0.0);
    for (std::size_t i = burn; i < chain.size(); ++i) {
        for (std::size_t d = 0; d < 4; ++d) {
            mean[d] += chain[i][d];
            squares[d] += chain[i][d] * chain[i][d];
        }
    }
    const double count = static_cast<double>(chain.size() - burn);
    for (std::size_t d = 0; d < 4; ++d) {
        mean[d] /= count;
        squares[d] = std::sqrt(std::max(squares[d] / count - mean[d] * mean[d], 0.0));
    }
    auto result = finish(context, "MCMC", "Bayesian posterior mean (adaptive Metropolis)",
                         coordinatesOf(mean));
    result.lidarDelay = mean[3];
    result.evaluations = evaluations;
    result.seconds = secondsSince(clock);
    result.note = "acceptance " +
                  std::to_string(static_cast<int>(100.0 * static_cast<double>(accepted) /
                                                  static_cast<double>(iterations))) +
                  " %, posterior sd of l " + std::to_string(squares[2] / mean[2] * 100.0) + " %";
    return result;
}

}  // namespace stiffness_study::schemes
