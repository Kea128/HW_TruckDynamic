#include "schemes.hpp"

#include "truck_model/dense_linear_algebra.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <stdexcept>

namespace stiffness_study::schemes {
namespace {

namespace tk = truck_model;
using Complex = std::complex<double>;

constexpr double kPi = 3.14159265358979323846;

double secondsSince(const std::chrono::steady_clock::time_point& start) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

struct LocalFit {
    double value{};
    double slope{};
    double curvature{};  // second derivative
    bool ok{};
};

// Local quadratic regression y ~ c0 + c1 s + c2 s^2, s = t - at, over the
// points with |s| <= h. `cursor` walks forward with increasing `at`.
LocalFit localQuadratic(const std::vector<double>& t, const std::vector<double>& y, double at,
                        double h, std::size_t& cursor) {
    while (cursor < t.size() && t[cursor] < at - h) {
        ++cursor;
    }
    double m[5] = {};
    double b[3] = {};
    std::size_t count = 0;
    for (std::size_t i = cursor; i < t.size() && t[i] <= at + h; ++i) {
        const double s = t[i] - at;
        double power = 1.0;
        for (int k = 0; k < 5; ++k) {
            m[k] += power;
            if (k < 3) {
                b[k] += power * y[i];
            }
            power *= s;
        }
        ++count;
    }
    LocalFit fit;
    if (count < 5) {
        return fit;
    }
    tk::DenseMatrix a(3, 3);
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            a(i, j) = m[i + j];
        }
    }
    tk::DenseMatrix lower;
    if (!tk::choleskyFactor(a, lower)) {
        return fit;
    }
    const auto c = tk::choleskySolve(lower, {b[0], b[1], b[2]});
    fit.value = c[0];
    fit.slope = c[1];
    fit.curvature = 2.0 * c[2];
    fit.ok = true;
    return fit;
}

struct Smoothed {
    std::vector<LocalFit> yawRate;
    std::vector<LocalFit> acceleration;
    std::vector<double> time;
};

Smoothed smoothVehicle(const tk::IdentificationSegment& segment, double h) {
    Smoothed out;
    std::vector<double> r;
    std::vector<double> a;
    for (const auto& s : segment.samples) {
        out.time.push_back(s.time);
        r.push_back(s.tractorYawRate);
        a.push_back(s.lateralAcceleration);
    }
    std::size_t c1 = 0;
    std::size_t c2 = 0;
    for (const double t : out.time) {
        out.yawRate.push_back(localQuadratic(out.time, r, t, h, c1));
        out.acceleration.push_back(localQuadratic(out.time, a, t, h, c2));
    }
    return out;
}

struct Regression {
    bool ok{};
    double inverse[3]{};  // 1/C1f, 1/C1r, 1/C2r
    double steeringOffset{};
    double lidarOffset{};
    double residualSteering{};      // RMS of the steering rows [rad]
    double residualArticulation{};  // RMS of the articulation rows [rad]
};

// One weighted least-squares pass of the slip-angle-difference identities with
// forces from the Newton-Euler equations (docs/5, appendix C.4).
Regression inverseDynamics(const Context& context, double tau, double c2rForGroup,
                           const std::vector<Smoothed>& vehicle, double weightA, double weightB) {
    const auto& v = context.vehicle;
    const double l1 = v.a1 + v.b1;
    const double l2 = v.a2 + v.b2;
    const double j1 = 0.0;  // single tractor rear axle in the study geometry
    const double j2 = c2rForGroup * v.semitrailerGroupRadius * v.semitrailerGroupRadius;
    const double bias = context.gyroBias;
    tk::DenseMatrix normal(5, 5);
    std::vector<double> rhs(5, 0.0);
    struct Row {
        double x[5];
        double y;
        bool articulation;
    };
    std::vector<Row> rows;
    for (std::size_t s = 0; s < context.segments.size(); ++s) {
        const auto& segment = context.segments[s];
        std::vector<double> scan;
        std::vector<double> phi;
        std::vector<std::pair<double, double>> points;
        for (const auto& packet : segment.lidar) {
            points.emplace_back(packet.arrivalTime - tau, packet.articulation);
        }
        std::sort(points.begin(), points.end());
        for (const auto& point : points) {
            scan.push_back(point.first);
            phi.push_back(point.second);
        }
        std::size_t cursor = 0;
        const auto& smoothed = vehicle[s];
        for (std::size_t k = 0; k < segment.samples.size(); ++k) {
            const auto& sample = segment.samples[k];
            const double u = sample.speed;
            const auto& yaw = smoothed.yawRate[k];
            const auto& acc = smoothed.acceleration[k];
            if (u < 8.0 || !yaw.ok || !acc.ok) {
                continue;
            }
            const double a = (acc.value - context.accelerometerBias) / context.accelerometerScale;
            if (std::abs(a) > 2.2) {
                continue;
            }
            const auto art = localQuadratic(scan, phi, sample.time, 0.6, cursor);
            if (!art.ok) {
                continue;
            }
            const double r1 = yaw.value - bias;
            const double r1dot = yaw.slope;
            const double r2 = r1 - art.slope;
            const double r2dot = r1dot - art.curvature;
            const double semitrailerAcceleration = a - v.d1 * r1dot - v.a2 * r2dot;
            const double m2 = v.iz2 * r2dot + j2 * r2 / u;
            const double hitch = -(m2 + v.b2 * v.m2 * semitrailerAcceleration) / l2;
            const double f2r = hitch + v.m2 * semitrailerAcceleration;
            const double m1 = v.iz1 * r1dot + j1 * r1 / u + v.d1 * hitch;
            const double f1f = (v.b1 * (v.m1 * a - hitch) + m1) / l1;
            const double f1r = (v.a1 * (v.m1 * a - hitch) - m1) / l1;
            rows.push_back({{f1f, -f1r, 0.0, 1.0, 0.0}, sample.steering - l1 * r1 / u, false});
            rows.push_back({{0.0, f1r, -f2r, 0.0, 1.0},
                            art.value + ((v.b1 - v.d1) * r1 - l2 * r2) / u, true});
        }
    }
    for (const auto& row : rows) {
        const double w = row.articulation ? weightB : weightA;
        for (std::size_t i = 0; i < 5; ++i) {
            rhs[i] += w * row.x[i] * row.y;
            for (std::size_t j = 0; j < 5; ++j) {
                normal(i, j) += w * row.x[i] * row.x[j];
            }
        }
    }
    Regression out;
    // Scale the unknowns so that the normal matrix is well conditioned.
    const double scale[5] = {1.0e-6, 1.0e-6, 1.0e-6, 1.0e-2, 1.0e-2};
    for (std::size_t i = 0; i < 5; ++i) {
        rhs[i] *= scale[i];
        for (std::size_t j = 0; j < 5; ++j) {
            normal(i, j) *= scale[i] * scale[j];
        }
    }
    tk::DenseMatrix lower;
    if (rows.empty() || !tk::choleskyFactor(normal, lower)) {
        return out;
    }
    auto solution = tk::choleskySolve(lower, rhs);
    for (std::size_t i = 0; i < 5; ++i) {
        solution[i] *= scale[i];
    }
    out.inverse[0] = solution[0];
    out.inverse[1] = solution[1];
    out.inverse[2] = solution[2];
    out.steeringOffset = solution[3];
    out.lidarOffset = solution[4];
    double sumA = 0.0;
    double sumB = 0.0;
    std::size_t countA = 0;
    std::size_t countB = 0;
    for (const auto& row : rows) {
        double predicted = 0.0;
        for (std::size_t i = 0; i < 5; ++i) {
            predicted += row.x[i] * solution[i];
        }
        const double e = row.y - predicted;
        if (row.articulation) {
            sumB += e * e;
            ++countB;
        } else {
            sumA += e * e;
            ++countA;
        }
    }
    out.residualSteering = std::sqrt(sumA / static_cast<double>(std::max<std::size_t>(countA, 1)));
    out.residualArticulation =
        std::sqrt(sumB / static_cast<double>(std::max<std::size_t>(countB, 1)));
    out.ok = solution[0] > 0.0 && solution[1] > 0.0 && solution[2] > 0.0;
    return out;
}

Complex sinc(double x) {
    return std::abs(x) < 1.0e-9 ? Complex(1.0, 0.0) : Complex(std::sin(x) / x, 0.0);
}

// Solve (j w I - A) x = b for the 4x4 (K27) matrix.
std::array<Complex, 4> resolvent(const tk::Matrix<4, 4>& a, const tk::Vector<4>& b, double w) {
    Complex m[4][5];
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            m[i][j] = Complex(-a[i][j], i == j ? w : 0.0);
        }
        m[i][4] = Complex(b[i], 0.0);
    }
    for (std::size_t c = 0; c < 4; ++c) {
        std::size_t pivot = c;
        for (std::size_t r = c + 1; r < 4; ++r) {
            if (std::abs(m[r][c]) > std::abs(m[pivot][c])) {
                pivot = r;
            }
        }
        if (pivot != c) {
            for (std::size_t k = 0; k < 5; ++k) {
                std::swap(m[c][k], m[pivot][k]);
            }
        }
        for (std::size_t r = c + 1; r < 4; ++r) {
            const Complex f = m[r][c] / m[c][c];
            for (std::size_t k = c; k < 5; ++k) {
                m[r][k] -= f * m[c][k];
            }
        }
    }
    std::array<Complex, 4> x{};
    for (std::size_t i = 4; i-- > 0;) {
        Complex value = m[i][4];
        for (std::size_t k = i + 1; k < 4; ++k) {
            value -= m[i][k] * x[k];
        }
        x[i] = value / m[i][i];
    }
    return x;
}

struct SpectralLine {
    double speed{};
    int channel{};  // 0 yaw rate, 1 lateral acceleration, 2 articulation
    double frequency{};
    Complex response;
    double variance{};
};

// Welch H1 estimate of the response of y to u on a uniform grid.
void welch(const std::vector<double>& u, const std::vector<double>& y, double dt,
           std::size_t length, double minimumFrequency, double maximumFrequency, double speed,
           int channel, std::vector<SpectralLine>& lines) {
    if (u.size() < length) {
        return;
    }
    const std::size_t hop = length / 2;
    std::vector<double> window(length);
    for (std::size_t n = 0; n < length; ++n) {
        window[n] = 0.5 - 0.5 * std::cos(2.0 * kPi * static_cast<double>(n) /
                                         static_cast<double>(length));
    }
    const double df = 1.0 / (static_cast<double>(length) * dt);
    const auto first = static_cast<std::size_t>(std::ceil(minimumFrequency / df));
    const auto last = static_cast<std::size_t>(std::floor(maximumFrequency / df));
    std::vector<Complex> suy(last + 1);
    std::vector<double> suu(last + 1, 0.0);
    std::vector<double> syy(last + 1, 0.0);
    std::size_t segments = 0;
    for (std::size_t start = 0; start + length <= u.size(); start += hop) {
        double mu = 0.0;
        double my = 0.0;
        for (std::size_t n = 0; n < length; ++n) {
            mu += u[start + n];
            my += y[start + n];
        }
        mu /= static_cast<double>(length);
        my /= static_cast<double>(length);
        for (std::size_t k = first; k <= last; ++k) {
            Complex uk;
            Complex yk;
            for (std::size_t n = 0; n < length; ++n) {
                const double angle =
                    -2.0 * kPi * static_cast<double>(k * n) / static_cast<double>(length);
                const Complex e(std::cos(angle), std::sin(angle));
                uk += window[n] * (u[start + n] - mu) * e;
                yk += window[n] * (y[start + n] - my) * e;
            }
            suy[k] += std::conj(uk) * yk;
            suu[k] += std::norm(uk);
            syy[k] += std::norm(yk);
        }
        ++segments;
    }
    for (std::size_t k = first; k <= last; ++k) {
        if (!(suu[k] > 0.0) || !(syy[k] > 0.0)) {
            continue;
        }
        const double coherence = std::norm(suy[k]) / (suu[k] * syy[k]);
        if (coherence < 0.5) {
            continue;
        }
        SpectralLine line;
        line.speed = speed;
        line.channel = channel;
        line.frequency = static_cast<double>(k) * df;
        line.response = suy[k] / suu[k];
        const double relative =
            (1.0 - coherence) / (2.0 * static_cast<double>(segments) * coherence);
        line.variance = std::max(relative, 1.0e-6) * std::norm(line.response);
        lines.push_back(line);
    }
}

double interpolate(const std::vector<double>& t, const std::vector<double>& y, double at) {
    if (at <= t.front()) {
        return y.front();
    }
    if (at >= t.back()) {
        return y.back();
    }
    const auto it = std::upper_bound(t.begin(), t.end(), at);
    const std::size_t i = static_cast<std::size_t>(it - t.begin());
    const double w = (at - t[i - 1]) / (t[i] - t[i - 1]);
    return y[i - 1] + w * (y[i] - y[i - 1]);
}

}  // namespace

// --------------------------------------------- inverse dynamics (beta-free)

SchemeResult inverseDynamicsScheme(const Context& context) {
    const auto clock = std::chrono::steady_clock::now();
    std::vector<Smoothed> vehicle;
    for (const auto& segment : context.segments) {
        vehicle.push_back(smoothVehicle(segment, 0.2));
    }
    double bestTau = context.nominalDelay;
    double bestResidual = 1e300;
    const double c2rStart = context.prior.stiffness.semitrailer;
    for (double tau = 0.10; tau <= 0.40 + 1e-9; tau += 0.025) {
        const auto fit = inverseDynamics(context, tau, c2rStart, vehicle, 1.0, 1.0);
        if (fit.ok && fit.residualArticulation < bestResidual) {
            bestResidual = fit.residualArticulation;
            bestTau = tau;
        }
    }
    // Refit at the best delay, weighting each row type by its residual level;
    // the semitrailer group moment uses the current C2r.
    Regression fit = inverseDynamics(context, bestTau, c2rStart, vehicle, 1.0, 1.0);
    for (int iteration = 0; iteration < 4 && fit.ok; ++iteration) {
        const double c2r = 1.0 / fit.inverse[2];
        const double sigmaA = std::max(fit.residualSteering, 1.0e-5);
        const double sigmaB = std::max(fit.residualArticulation, 1.0e-5);
        fit = inverseDynamics(context, bestTau, c2r, vehicle, 1.0 / (sigmaA * sigmaA),
                              1.0 / (sigmaB * sigmaB));
    }
    SchemeResult result;
    if (!fit.ok) {
        result.id = "ID";
        result.name = "inverse dynamics, slip-angle differences";
        result.note = "regression gave a non-positive compliance";
    } else {
        const tk::CorneringStiffness stiffness{1.0 / fit.inverse[0], 1.0 / fit.inverse[1],
                                               1.0 / fit.inverse[2]};
        result = finish(context, "ID", "inverse dynamics, slip-angle differences",
                        tk::coordinatesFromStiffness(context.loads, stiffness));
    }
    result.lidarDelay = bestTau;
    result.seconds = secondsSince(clock);
    return result;
}

// --------------------------------------------------- frequency-domain fit

SchemeResult frequencyScheme(const Context& context, double maximumFrequency) {
    const auto clock = std::chrono::steady_clock::now();
    std::vector<SpectralLine> lines;
    for (std::size_t s = 0; s < context.segments.size(); ++s) {
        if (context.segmentKind[s] != "pseudo-random steer") {
            continue;
        }
        const auto& segment = context.segments[s];
        const auto& samples = segment.samples;
        const double dt = samples[1].time - samples[0].time;
        const auto trim = static_cast<std::size_t>(std::llround(4.0 / dt));
        if (samples.size() < 2 * trim + 1024) {
            continue;
        }
        std::vector<double> t;
        std::vector<double> u;
        std::vector<double> r;
        std::vector<double> a;
        for (std::size_t k = trim; k + trim < samples.size(); ++k) {
            t.push_back(samples[k].time);
            u.push_back(samples[k].steering);
            r.push_back(samples[k].tractorYawRate);
            a.push_back(samples[k].lateralAcceleration);
        }
        const double speed = context.segmentSpeed[s];
        welch(u, r, dt, 1024, 0.04, maximumFrequency, speed, 0, lines);
        welch(u, a, dt, 1024, 0.04, maximumFrequency, speed, 1, lines);
        // Articulation: arrival-time series resampled on a 10 Hz grid.
        std::vector<std::pair<double, double>> packets;
        for (const auto& packet : segment.lidar) {
            packets.emplace_back(packet.arrivalTime, packet.articulation);
        }
        std::sort(packets.begin(), packets.end());
        std::vector<double> pt;
        std::vector<double> pv;
        for (const auto& packet : packets) {
            pt.push_back(packet.first);
            pv.push_back(packet.second);
        }
        if (pt.size() < 300) {
            continue;
        }
        std::vector<double> gu;
        std::vector<double> gphi;
        for (double tg = t.front(); tg <= t.back(); tg += 0.1) {
            gu.push_back(interpolate(t, u, tg));
            gphi.push_back(interpolate(pt, pv, tg));
        }
        welch(gu, gphi, 0.1, 256, 0.04, maximumFrequency, speed, 2, lines);
    }
    const auto& config = context.prediction;
    const double jitterWidth = context.sensors.lidarDelayMaximum - context.sensors.lidarDelayMinimum;
    std::size_t evaluations = 0;
    const tk::ResidualFunction residuals = [&](const std::vector<double>& t) {
        ++evaluations;
        tk::PredictionErrorEvaluation e;
        const tk::StiffnessCoordinates c{t[0], t[1], t[2]};
        if (!tk::coordinatesAdmissible(c)) {
            return e;
        }
        const auto model =
            tk::withStiffness(context.vehicle, tk::stiffnessFromCoordinates(context.loads, c));
        e.innovations.resize(2 * lines.size());
        e.variances.resize(2 * lines.size());
        double cost = 0.0;
        double lastSpeed = -1.0;
        tk::DynamicLinearModel dynamic;
        for (std::size_t i = 0; i < lines.size(); ++i) {
            const auto& line = lines[i];
            if (line.speed != lastSpeed) {
                auto p = model;
                p.vx = line.speed;
                dynamic = tk::buildDynamicModel(p);
                lastSpeed = line.speed;
            }
            const double w = 2.0 * kPi * line.frequency;
            const auto x = resolvent(dynamic.a, dynamic.b, w);
            Complex predicted;
            if (line.channel == 0) {
                predicted = x[1];
            } else if (line.channel == 1) {
                const double arm = config.imuLeverArm;
                Complex f = dynamic.b[0] + arm * dynamic.b[1];
                for (std::size_t k = 0; k < 4; ++k) {
                    f += (dynamic.a[0][k] + arm * dynamic.a[1][k]) * x[k];
                }
                f += line.speed * x[1];
                predicted = config.accelerometerScale * f;
            } else {
                const Complex delay = std::exp(Complex(0.0, -w * t[3]));
                const Complex jitter = sinc(0.5 * w * jitterWidth);
                const Complex grid = sinc(0.5 * w * 0.1) * sinc(0.5 * w * 0.1);
                predicted = x[3] * delay * jitter * grid;
            }
            const Complex residual = line.response - predicted;
            e.innovations[2 * i] = residual.real();
            e.innovations[2 * i + 1] = residual.imag();
            e.variances[2 * i] = line.variance;
            e.variances[2 * i + 1] = line.variance;
            cost += std::norm(residual) / line.variance;
        }
        e.measurements = 2 * lines.size();
        e.cost = cost;
        e.sumSquares = cost;
        e.valid = std::isfinite(cost);
        return e;
    };
    const auto& prior = context.prior;
    tk::DenseMatrix information(4, 4);
    {
        tk::DenseMatrix c(3, 3);
        for (std::size_t i = 0; i < 3; ++i) {
            for (std::size_t j = 0; j < 3; ++j) {
                c(i, j) = prior.coordinateCovariance[i][j];
            }
        }
        tk::DenseMatrix lower;
        if (!tk::choleskyFactor(c, lower)) {
            throw std::runtime_error("frequency: prior covariance");
        }
        const auto inverse = tk::choleskyInverse(lower);
        for (std::size_t i = 0; i < 3; ++i) {
            for (std::size_t j = 0; j < 3; ++j) {
                information(i, j) = inverse(i, j);
            }
        }
        information(3, 3) = 1.0 / (0.1 * 0.1);
    }
    tk::ScoringOptions options;
    options.scale = {std::sqrt(prior.coordinateCovariance[0][0]),
                     std::sqrt(prior.coordinateCovariance[1][1]),
                     std::sqrt(prior.coordinateCovariance[2][2]), 0.1};
    options.lower = {-1e300, -1e300, -1e300, 0.0};
    options.upper = {1e300, 1e300, 1e300, 0.6};
    const std::vector<double> mean{prior.coordinates.understeerGradient,
                                   prior.coordinates.articulationGradient,
                                   prior.coordinates.slipLevel, 0.2};
    const auto solved = tk::fisherScoring(
        residuals,
        {context.start.understeerGradient, context.start.articulationGradient,
         context.start.slipLevel, 0.2},
        mean, information, options);
    auto result = finish(context, maximumFrequency < 1.0 ? "FD-low" : "FD",
                         maximumFrequency < 1.0 ? "frequency-domain fit, <= 0.8 Hz"
                                                : "frequency-domain fit, <= 1.5 Hz",
                         {solved.parameters[0], solved.parameters[1], solved.parameters[2]});
    result.lidarDelay = solved.parameters[3];
    result.evaluations = evaluations;
    result.seconds = secondsSince(clock);
    result.note = "lines " + std::to_string(lines.size());
    return result;
}

}  // namespace stiffness_study::schemes
