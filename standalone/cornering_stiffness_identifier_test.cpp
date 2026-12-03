// Self-contained test of cornering_stiffness_identifier.hpp (C++17 standard
// library only, docs/5 appendix D):
//  1. the (K27) matrices of the class against an independent build from the
//     formulas of docs/1 (K17)-(K27) with the group terms of docs/5 (S13b);
//  2. identification on data simulated from (K27) with sensor noise, offsets,
//     an accelerometer scale and lidar delays of 100-400 ms (arrival time only);
//  3. invalid input is reported in Result::ok / message, nothing is thrown.
// Exit code 0 when every check passes.
#include "cornering_stiffness_identifier.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

namespace {

constexpr double kDeg = 0.017453292519943295;
constexpr double kPi = 3.14159265358979323846;

int failures = 0;

void check(bool passed, const char* what, double value, double reference) {
    std::printf("  %-52s %s  (%.6g, reference %.6g)\n", what, passed ? "ok  " : "FAIL", value,
                reference);
    failures += passed ? 0 : 1;
}

// Gaussian noise from a fully specified engine and Box-Muller.
class Noise {
public:
    explicit Noise(std::uint64_t seed) : engine_(seed) {}
    double uniform() { return static_cast<double>(engine_() >> 11) * 0x1.0p-53; }
    double uniform(double lower, double upper) { return lower + (upper - lower) * uniform(); }
    double normal() {
        const double u1 = std::max(uniform(), 1.0e-300);
        const double u2 = uniform();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * kPi * u2);
    }

private:
    std::mt19937_64 engine_;
};

// (K27) straight from docs/1: M_e (K17), K_e (K18) with -C lambda^2 / U on the
// two yaw diagonals (docs/5 (S13b)), k_phi and G_e (K19), then (K24)-(K27).
csi::LinearModel docs1Model(const csi::Vehicle& v, const csi::Stiffness& c, double u) {
    const double l2 = v.a2 + v.b2;
    const double c1f = c.tractorFront;
    const double c1r = c.tractorRear;
    const double c2r = c.semitrailer;
    const double me[3][3] = {{v.m1 + v.m2, -v.m2 * v.d1, -v.m2 * v.a2},
                             {-v.m2 * v.d1, v.i1 + v.m2 * v.d1 * v.d1, v.m2 * v.d1 * v.a2},
                             {-v.m2 * v.a2, v.m2 * v.d1 * v.a2, v.i2 + v.m2 * v.a2 * v.a2}};
    const double coupling = (-v.a1 * c1f + v.b1 * c1r + v.d1 * c2r) / u;
    double ke[3][3] = {
        {-(c1f + c1r + c2r) / u, coupling - (v.m1 + v.m2) * u, l2 * c2r / u},
        {coupling, -(v.a1 * v.a1 * c1f + v.b1 * v.b1 * c1r + v.d1 * v.d1 * c2r) / u + v.m2 * v.d1 * u,
         -v.d1 * l2 * c2r / u},
        {l2 * c2r / u, -v.d1 * l2 * c2r / u + v.m2 * v.a2 * u, -l2 * l2 * c2r / u}};
    ke[1][1] -= c1r * v.tractorRearGroupRadius * v.tractorRearGroupRadius / u;
    ke[2][2] -= c2r * v.semitrailerGroupRadius * v.semitrailerGroupRadius / u;
    const double kphi[3] = {-c2r, v.d1 * c2r, l2 * c2r};
    const double ge[3] = {c1f, v.a1 * c1f, 0.0};
    // M_e^-1 by cofactors.
    const double det = me[0][0] * (me[1][1] * me[2][2] - me[1][2] * me[2][1]) -
                       me[0][1] * (me[1][0] * me[2][2] - me[1][2] * me[2][0]) +
                       me[0][2] * (me[1][0] * me[2][1] - me[1][1] * me[2][0]);
    double inv[3][3];
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            const std::size_t r0 = (j + 1) % 3;
            const std::size_t r1 = (j + 2) % 3;
            const std::size_t c0 = (i + 1) % 3;
            const std::size_t c1 = (i + 2) % 3;
            inv[i][j] = (me[r0][c0] * me[r1][c1] - me[r0][c1] * me[r1][c0]) / det;
        }
    }
    csi::LinearModel out;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            for (std::size_t k = 0; k < 3; ++k) {
                out.a[i][j] += inv[i][k] * ke[k][j];
            }
        }
        for (std::size_t k = 0; k < 3; ++k) {
            out.a[i][3] += inv[i][k] * kphi[k];
            out.b[i] += inv[i][k] * ge[k];
        }
    }
    out.a[3] = {0.0, 1.0, -1.0, 0.0};
    return out;
}

void testModelAgainstDocs1() {
    std::printf("(K27) of the class against docs/1 (K17)-(K27) with (S13b)\n");
    csi::Vehicle v{8000.0, 25000.0, 1.5, 2.5, 2.2, 18000.0, 140000.0, 4.0, 3.0, 0.68, 1.0696};
    const csi::Stiffness c{224.9e3, 585.5e3, 724.1e3};
    double worst = 0.0;
    for (const double u : {5.0, 12.0, 20.0, 27.0}) {
        const auto mine = csi::CorneringStiffnessIdentifier::model(v, c, u);
        const auto reference = docs1Model(v, c, u);
        for (std::size_t i = 0; i < 4; ++i) {
            for (std::size_t j = 0; j < 4; ++j) {
                const double scale = std::max(1.0, std::abs(reference.a[i][j]));
                worst = std::max(worst, std::abs(mine.a[i][j] - reference.a[i][j]) / scale);
            }
            const double scale = std::max(1.0, std::abs(reference.b[i]));
            worst = std::max(worst, std::abs(mine.b[i] - reference.b[i]) / scale);
        }
    }
    check(worst < 1.0e-10, "largest relative difference of A_p, B_p", worst, 1.0e-10);
    const auto loads = csi::CorneringStiffnessIdentifier::axleLoads(v);
    const double total = (v.m1 + v.m2) * csi::CorneringStiffnessIdentifier::kGravity;
    check(std::abs(loads[0] + loads[1] + loads[2] - total) < 1.0e-6 * total,
          "axle loads (S6) add up to the total weight", loads[0] + loads[1] + loads[2], total);
}

// ---- Data: (K27) integrated by RK4 at 2 ms, sampled like the real sensors.

struct Truth {
    csi::Vehicle vehicle{};
    csi::Stiffness stiffness{};
    double steeringOffset{0.12 * kDeg};
    double yawRateBias{0.15 * kDeg};
    double lidarOffset{0.3 * kDeg};
    double accelerometerScale{1.0589};
    double accelerometerBias{0.04};
};

// Steady-state lateral acceleration per unit steering at speed u: U r / delta
// with A x + B delta = 0 solved by Gaussian elimination.
double lateralGain(const csi::LinearModel& m, double u) {
    double a[4][5];
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            a[i][j] = m.a[i][j];
        }
        a[i][4] = -m.b[i];
    }
    for (std::size_t c = 0; c < 4; ++c) {
        std::size_t pivot = c;
        for (std::size_t r = c + 1; r < 4; ++r) {
            pivot = std::abs(a[r][c]) > std::abs(a[pivot][c]) ? r : pivot;
        }
        for (std::size_t j = 0; j < 5; ++j) {
            std::swap(a[c][j], a[pivot][j]);
        }
        for (std::size_t r = 0; r < 4; ++r) {
            const double f = r == c ? 0.0 : a[r][c] / a[c][c];
            for (std::size_t j = 0; j < 5; ++j) {
                a[r][j] -= f * a[c][j];
            }
        }
    }
    const double yawRate = a[1][4] / a[1][1];
    return u * yawRate;
}

csi::Segment simulate(const Truth& truth, double speed, const std::vector<double>& steering,
                      double step, Noise& noise) {
    const auto m = docs1Model(truth.vehicle, truth.stiffness, speed);
    const auto derivative = [&](const std::array<double, 4>& x, double delta) {
        std::array<double, 4> dx{};
        for (std::size_t i = 0; i < 4; ++i) {
            for (std::size_t j = 0; j < 4; ++j) {
                dx[i] += m.a[i][j] * x[j];
            }
            dx[i] += m.b[i] * delta;
        }
        return dx;
    };
    csi::Segment segment;
    std::array<double, 4> x{};
    std::vector<std::pair<double, double>> scans;  // (scan time, articulation)
    const std::size_t perSample = 10;               // 50 Hz
    const std::size_t perScan = 50;                 // 10 Hz
    const std::size_t phase = static_cast<std::size_t>(noise.uniform() * perScan);
    for (std::size_t i = 0; i + 1 < steering.size(); ++i) {
        const double t = static_cast<double>(i) * step;
        if (i % perSample == 0) {
            const auto dx = derivative(x, steering[i]);
            csi::Sample s;
            s.time = t;
            s.steering = steering[i] + truth.steeringOffset + 0.02 * kDeg * noise.normal();
            s.yawRate = x[1] + truth.yawRateBias + 0.1 * kDeg * noise.normal();
            s.lateralAcceleration = truth.accelerometerScale * (dx[0] + speed * x[1]) +
                                    truth.accelerometerBias + 0.05 * noise.normal();
            s.speed = speed + 0.02 * noise.normal();
            segment.samples.push_back(s);
        }
        if (i >= phase && (i - phase) % perScan == 0) {
            scans.emplace_back(t, x[3]);
        }
        // RK4 with the steering interpolated linearly inside the step.
        const double d0 = steering[i];
        const double d1 = steering[i + 1];
        const double dm = 0.5 * (d0 + d1);
        const auto k1 = derivative(x, d0);
        std::array<double, 4> y{};
        for (std::size_t j = 0; j < 4; ++j) y[j] = x[j] + 0.5 * step * k1[j];
        const auto k2 = derivative(y, dm);
        for (std::size_t j = 0; j < 4; ++j) y[j] = x[j] + 0.5 * step * k2[j];
        const auto k3 = derivative(y, dm);
        for (std::size_t j = 0; j < 4; ++j) y[j] = x[j] + step * k3[j];
        const auto k4 = derivative(y, d1);
        for (std::size_t j = 0; j < 4; ++j) {
            x[j] += step / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
        }
    }
    const double last = segment.samples.back().time;
    for (const auto& scan : scans) {
        const double arrival = scan.first + noise.uniform(0.1, 0.4);
        if (arrival <= last) {
            segment.lidar.push_back(
                {arrival, scan.second + truth.lidarOffset + 0.5 * kDeg * noise.normal()});
        }
    }
    std::sort(segment.lidar.begin(), segment.lidar.end(),
              [](const csi::LidarPacket& a, const csi::LidarPacket& b) {
                  return a.arrivalTime < b.arrivalTime;
              });
    return segment;
}

double blend(double s) {
    const double clamped = std::min(std::max(s, 0.0), 1.0);
    return 0.5 - 0.5 * std::cos(kPi * clamped);
}

// Quasi-steady staircase, sine steer and pseudo-random steer at one speed,
// each starting with straight running (docs/5 section 7.1).
std::vector<std::vector<double>> manoeuvres(double gain, double step) {
    std::vector<std::vector<double>> out(3);
    auto& stairs = out[0];
    const auto hold = [&](double duration, double value) {
        for (int i = 0; i < static_cast<int>(std::lround(duration / step)); ++i) {
            stairs.push_back(value);
        }
    };
    const auto ramp = [&](double duration, double from, double to) {
        const int count = static_cast<int>(std::lround(duration / step));
        for (int i = 1; i <= count; ++i) {
            stairs.push_back(from + (to - from) * blend(static_cast<double>(i) / count));
        }
    };
    hold(3.0, 0.0);
    double level = 0.0;
    for (const double side : {1.0, -1.0}) {
        for (const double ay : {0.5, 1.0, 1.5}) {
            ramp(3.0, level, side * ay / gain);
            level = side * ay / gain;
            hold(4.0, level);
        }
        ramp(3.0, level, 0.0);
        level = 0.0;
        hold(3.0, 0.0);
    }
    auto& sine = out[1];
    const auto lead = static_cast<std::size_t>(std::lround(2.0 / step));
    sine.assign(lead, 0.0);
    const double active = 4.0 / 0.3;
    for (int i = 1; i <= static_cast<int>(std::lround(active / step)); ++i) {
        const double t = i * step;
        const double fade = std::min(blend(t / (0.5 / 0.3)), blend((active - t) / (0.5 / 0.3)));
        sine.push_back(1.5 / gain * fade * std::sin(2.0 * kPi * 0.3 * t));
    }
    sine.resize(sine.size() + static_cast<std::size_t>(std::lround(3.0 / step)), 0.0);
    auto& random = out[2];
    random.assign(lead, 0.0);
    Noise phases(31);
    std::vector<double> frequency(40);
    std::vector<double> phase(40);
    for (std::size_t k = 0; k < 40; ++k) {
        frequency[k] = 0.05 * std::pow(1.5 / 0.05, static_cast<double>(k) / 39.0);
        phase[k] = 2.0 * kPi * phases.uniform();
    }
    const double duration = 60.0;
    const auto count = static_cast<std::size_t>(std::lround(duration / step));
    std::vector<double> raw(count);
    double squares = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        double value = 0.0;
        for (std::size_t k = 0; k < 40; ++k) {
            value += std::cos(2.0 * kPi * frequency[k] * static_cast<double>(i) * step + phase[k]);
        }
        raw[i] = value;
        squares += value * value;
    }
    const double scale = 1.0 / gain / std::sqrt(squares / static_cast<double>(count));
    for (std::size_t i = 0; i < count; ++i) {
        const double t = static_cast<double>(i) * step;
        random.push_back(scale * std::min(blend(t / 2.0), blend((duration - t) / 2.0)) * raw[i]);
    }
    random.resize(random.size() + static_cast<std::size_t>(std::lround(2.0 / step)), 0.0);
    return out;
}

void testIdentification() {
    std::printf("identification on (K27) data with noise, offsets and lidar delay\n");
    Truth truth;
    truth.vehicle = {8000.0, 25000.0, 1.5, 2.5, 2.5, 18000.0, 140000.0, 4.0, 3.0, 0.0, 1.0696};
    truth.stiffness = {224.9e3, 585.5e3, 724.1e3};
    const double step = 0.002;
    Noise noise(2026);
    std::vector<csi::Segment> segments;
    for (const double speed : {10.0, 15.0, 20.0}) {
        const double gain =
            lateralGain(docs1Model(truth.vehicle, truth.stiffness, speed), speed);
        for (const auto& steering : manoeuvres(gain, step)) {
            segments.push_back(simulate(truth, speed, steering, step, noise));
        }
    }
    csi::Config config;
    config.lidarDelayJitterStd = 0.3 / std::sqrt(12.0);
    const csi::CorneringStiffnessIdentifier identifier(truth.vehicle, config);
    const auto r = identifier.identify(segments);
    check(r.ok, "identification succeeded", r.ok ? 1.0 : 0.0, 1.0);
    const auto relative = [](double value, double reference) {
        return std::abs(value / reference - 1.0);
    };
    check(relative(r.stiffness.tractorFront, truth.stiffness.tractorFront) < 0.01,
          "C1f within 1 %", r.stiffness.tractorFront, truth.stiffness.tractorFront);
    check(relative(r.stiffness.tractorRear, truth.stiffness.tractorRear) < 0.01,
          "C1r within 1 %", r.stiffness.tractorRear, truth.stiffness.tractorRear);
    check(relative(r.stiffness.semitrailer, truth.stiffness.semitrailer) < 0.02,
          "C2r within 2 %", r.stiffness.semitrailer, truth.stiffness.semitrailer);
    check(r.lidarDelay == config.lidarDelay && r.lidarDelayStd == 0.0,
          "the known mean lidar delay is used", r.lidarDelay, config.lidarDelay);
    check(std::abs(r.steeringOffset - truth.steeringOffset) < 0.01 * kDeg,
          "steering offset from the lead-ins", r.steeringOffset, truth.steeringOffset);
    check(std::abs(r.yawRateBias - truth.yawRateBias) < 0.02 * kDeg,
          "gyro bias from the lead-ins", r.yawRateBias, truth.yawRateBias);
    check(std::abs(r.lidarOffset - truth.lidarOffset) < 0.15 * kDeg,
          "lidar offset from the lead-ins", r.lidarOffset, truth.lidarOffset);
    check(relative(r.accelerometerScale, truth.accelerometerScale) < 0.01,
          "accelerometer scale in closed form", r.accelerometerScale, truth.accelerometerScale);
    for (std::size_t c = 0; c < 3; ++c) {
        check(r.normalizedResidual[c] > 0.8 && r.normalizedResidual[c] < 1.25,
              "normalized residual near 1", r.normalizedResidual[c], 1.0);
        check(std::isfinite(r.relativeStd[c]) && r.relativeStd[c] > 0.0 && r.relativeStd[c] < 0.02,
              "Gauss-Newton 1 sigma available", r.relativeStd[c], 0.02);
    }
    check(r.segments.size() == segments.size(), "one diagnostics entry per segment",
          static_cast<double>(r.segments.size()), static_cast<double>(segments.size()));
    std::printf("  C = %.1f / %.1f / %.1f kN/rad, delay %.4f s, J %.3f, swarm %zu it, %zu LM steps, %zu evaluations\n",
                r.stiffness.tractorFront / 1e3, r.stiffness.tractorRear / 1e3,
                r.stiffness.semitrailer / 1e3, r.lidarDelay, r.cost, r.iterations,
                r.refinementSteps, r.evaluations);
}

void testInvalidInput() {
    std::printf("invalid input is reported, not thrown\n");
    const csi::Vehicle good{8000.0, 25000.0, 1.5, 2.5, 2.5, 18000.0, 140000.0, 4.0, 3.0, 0.0, 0.0};
    csi::Vehicle bad = good;
    bad.m1 = 0.0;
    const auto noSegments = csi::CorneringStiffnessIdentifier(good).identify({});
    check(!noSegments.ok && !noSegments.message.empty(), "no segments", 0.0, 0.0);
    csi::Segment segment;
    for (int i = 0; i < 300; ++i) {
        segment.samples.push_back({0.02 * i, 0.0, 0.0, 0.0, 15.0});
    }
    segment.lidar.push_back({5.9, 0.0});  // arrives after every lead-in
    const auto badVehicle = csi::CorneringStiffnessIdentifier(bad).identify({segment});
    check(!badVehicle.ok && badVehicle.message.find("m1") != std::string::npos,
          "non-positive mass", 0.0, 0.0);
    const auto noLeadIn = csi::CorneringStiffnessIdentifier(good).identify({segment});
    check(!noLeadIn.ok && noLeadIn.message.find("lead-in") != std::string::npos,
          "no lidar packet inside the lead-in", 0.0, 0.0);
}

}  // namespace

int main() {
    testModelAgainstDocs1();
    testInvalidInput();
    testIdentification();
    if (failures == 0) {
        std::printf("All standalone identifier checks passed.\n");
    } else {
        std::printf("%d standalone identifier checks FAILED.\n", failures);
    }
    return failures == 0 ? 0 : 1;
}
