// Self-contained test of periodic_pso_identifier.hpp (C++17 standard library
// only, docs/5 section 9.10). One tractor drives alone, coupled with a
// semitrailer under a total-mass estimate, and alone again; (S37b) and (K27)
// are integrated by RK4 and sampled like the real sensors (offsets, noise, an
// accelerometer scale, lidar delays of 100-400 ms known by arrival only):
//  1. (S37b) and the tractor-alone loads and prior of the header;
//  2. straight-start segments are detected and the batches land near the truth;
//  3. the result gates: batches on a banked road (the bank in the specific
//     force) and poorly determined ones are not published, good ones are;
//  4. start values after a switch come from the memory (S40a) or the prior;
//  5. the total-mass estimate is applied (S40b), a loading event resets;
//  6. the asynchronous path reproduces the synchronous one bit for bit,
//     discards stale outcomes, gates before it carries results across a load
//     change;
//  7. invalid input is rejected and counted, nothing is thrown.
// Exit code 0 when every check passes.
#include "periodic_pso_identifier.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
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

double relative(double value, double reference) { return std::abs(value / reference - 1.0); }

bool same(const csi::Stiffness& a, const csi::Stiffness& b) {
    return a.tractorFront == b.tractorFront && a.tractorRear == b.tractorRear &&
           a.semitrailer == b.semitrailer;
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

// ---- Truth: (S37b) alone, (K27) coupled -------------------------------------

struct Truth {
    csi::Vehicle vehicle{8000.0, 25000.0, 1.5, 2.5, 2.5, 18000.0, 140000.0, 4.0, 3.0, 0.0, 1.0696};
    csi::Stiffness alone{224.9e3, 194.7e3, 0.0};
    csi::Stiffness coupled{224.9e3, 585.5e3, 724.1e3};
    double steeringOffset{0.12 * kDeg};
    double yawRateBias{0.15 * kDeg};
    double lidarOffset{0.3 * kDeg};
    double accelerometerScale{1.0589};
    double accelerometerBias{0.04};
};

// (S37b) as written in docs/5 section 9.2, independently of the header.
csi::TractorLinearModel docsTractorModel(const csi::Vehicle& v, const csi::Stiffness& c,
                                         double u) {
    const double c1f = c.tractorFront;
    const double c1r = c.tractorRear;
    const double group = c1r * v.tractorRearGroupRadius * v.tractorRearGroupRadius;
    csi::TractorLinearModel m;
    m.a[0][0] = -(c1f + c1r) / (v.m1 * u);
    m.a[0][1] = (v.b1 * c1r - v.a1 * c1f) / (v.m1 * u) - u;
    m.a[1][0] = (v.b1 * c1r - v.a1 * c1f) / (v.i1 * u);
    m.a[1][1] = -(v.a1 * v.a1 * c1f + v.b1 * v.b1 * c1r + group) / (v.i1 * u);
    m.b[0] = c1f / v.m1;
    m.b[1] = v.a1 * c1f / v.i1;
    return m;
}

// Four states either way; alone r2 and phi stay zero.
csi::LinearModel truthModel(const Truth& truth, bool coupled, double speed) {
    csi::LinearModel m;
    if (coupled) {
        m = csi::CorneringStiffnessIdentifier::model(truth.vehicle, truth.coupled, speed);
    } else {
        const auto t = docsTractorModel(truth.vehicle, truth.alone, speed);
        for (std::size_t i = 0; i < 2; ++i) {
            m.a[i][0] = t.a[i][0];
            m.a[i][1] = t.a[i][1];
            m.b[i] = t.b[i];
        }
    }
    return m;
}

// Road-wheel angle of the steady state with U r1 = U r2 = lateral on the bank
// field gb: rows 0..n-1 of A x + B delta + e1 gb = 0 for [vy1, (phi,) delta].
double steadySteering(const csi::LinearModel& m, bool coupled, double u, double lateral,
                      double gb) {
    const std::size_t n = coupled ? 3 : 2;
    const double r = lateral / u;
    std::array<std::array<double, 4>, 3> a{};
    for (std::size_t i = 0; i < n; ++i) {
        a[i][0] = m.a[i][0];
        if (coupled) {
            a[i][1] = m.a[i][3];
        }
        a[i][n - 1] = m.b[i];
        a[i][n] = -(m.a[i][1] + m.a[i][2]) * r - (i == 0 ? gb : 0.0);
    }
    for (std::size_t c = 0; c < n; ++c) {
        std::size_t pivot = c;
        for (std::size_t row = c + 1; row < n; ++row) {
            pivot = std::abs(a[row][c]) > std::abs(a[pivot][c]) ? row : pivot;
        }
        std::swap(a[c], a[pivot]);
        for (std::size_t row = 0; row < n; ++row) {
            const double f = row == c ? 0.0 : a[row][c] / a[c][c];
            for (std::size_t j = 0; j <= n; ++j) {
                a[row][j] -= f * a[c][j];
            }
        }
    }
    return a[n - 1][n] / a[n - 1][n - 1];
}

double blend(double s) {
    const double clamped = std::min(std::max(s, 0.0), 1.0);
    return 0.5 - 0.5 * std::cos(kPi * clamped);
}

// Target lateral acceleration of one 30 s manoeuvre that starts and ends at
// zero: pseudo-random steer, sine steer or staircase. [m/s^2]
std::vector<double> manoeuvre(std::size_t kind, double step, Noise& noise) {
    const double duration = 30.0;
    const auto count = static_cast<std::size_t>(std::lround(duration / step));
    std::vector<double> out(count);
    if (kind == 0) {
        std::array<double, 30> frequency{};
        std::array<double, 30> phase{};
        for (std::size_t k = 0; k < frequency.size(); ++k) {
            frequency[k] = 0.05 * std::pow(1.2 / 0.05, static_cast<double>(k) / 29.0);
            phase[k] = 2.0 * kPi * noise.uniform();
        }
        double squares = 0.0;
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            double value = 0.0;
            for (std::size_t k = 0; k < frequency.size(); ++k) {
                value += std::cos(2.0 * kPi * frequency[k] * t + phase[k]);
            }
            out[i] = value;
            squares += value * value;
        }
        const double scale = 1.0 / std::sqrt(squares / static_cast<double>(count));
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            out[i] *= scale * std::min(blend(t / 2.0), blend((duration - t) / 2.0));
        }
    } else if (kind == 1) {
        const double frequency = 0.3;
        const double fade = 0.5 / frequency;
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            out[i] = 1.5 * std::min(blend(t / fade), blend((duration - t) / fade)) *
                     std::sin(2.0 * kPi * frequency * t);
        }
    } else {
        const std::array<double, 6> levels{0.7, 1.4, 0.0, -0.7, -1.4, 0.0};
        double level = 0.0;
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            const auto stage = std::min(static_cast<std::size_t>(t / 5.0), levels.size() - 1);
            level = stage == 0 ? 0.0 : levels[stage - 1];
            out[i] = level + (levels[stage] - level) * blend((t - 5.0 * static_cast<double>(stage)) / 2.0);
        }
    }
    return out;
}

struct Profile {
    double step{0.002};
    std::vector<double> lateral;  // intended U r [m/s^2]
    std::vector<double> speed;    // [m/s]
    std::vector<double> bank;     // in-plane gravity g_b [m/s^2]
};

// Blocks of 6 s straight running, during which the speed moves to the block's,
// and a 30 s manoeuvre; 6 s straight at the end. Banked: the crossfall changes
// side (2 %) on every straight and the curves carry up to 2.5 % more.
Profile phaseProfile(std::size_t blocks, bool banked, Noise& noise) {
    const std::array<double, 5> speeds{14.0, 18.0, 22.0, 16.0, 20.0};
    const double g = csi::kStiffnessGravity;
    Profile p;
    const auto straight = static_cast<std::size_t>(std::lround(6.0 / p.step));
    double speed = speeds[0];
    double crossfall = banked ? 0.02 : 0.0;
    for (std::size_t b = 0; b <= blocks; ++b) {
        const double target = b < blocks ? speeds[b % speeds.size()] : speed;
        for (std::size_t i = 0; i < straight; ++i) {
            const double t = static_cast<double>(i) * p.step;
            p.speed.push_back(speed + (target - speed) * blend(t / 4.0));
            p.lateral.push_back(0.0);
            p.bank.push_back(g * crossfall * (1.0 - 2.0 * blend(t / 4.0)));
        }
        speed = target;
        crossfall = -crossfall;
        if (b < blocks) {
            for (const double acceleration : manoeuvre(b % 3, p.step, noise)) {
                p.speed.push_back(speed);
                p.lateral.push_back(acceleration);
                p.bank.push_back(g * (crossfall + (banked ? 0.025 * acceleration / 1.4 : 0.0)));
            }
        }
    }
    return p;
}

struct Drive {
    std::vector<csi::Sample> samples;  // 20 Hz
    std::vector<csi::LidarPacket> lidar;  // 10 Hz, in arrival order
};

// RK4 at the profile step with the model at the mid-step speed, steering and
// bank linear inside the step; the steering holds the intended curvature on
// the bank.
Drive simulate(const Truth& truth, bool coupled, const Profile& profile, Noise& noise) {
    const double h = profile.step;
    const std::size_t perSample = 25;
    const std::size_t perScan = 50;
    const auto phase = static_cast<std::size_t>(noise.uniform() * static_cast<double>(perScan));
    std::vector<double> steering(profile.speed.size());
    for (std::size_t i = 0; i < steering.size(); ++i) {
        const double u = profile.speed[i];
        steering[i] = steadySteering(truthModel(truth, coupled, u), coupled, u, profile.lateral[i],
                                     profile.bank[i]);
    }
    const auto derivative = [](const csi::LinearModel& m, const csi::Vec4& x, double delta,
                               double gb) {
        csi::Vec4 dx{};
        for (std::size_t i = 0; i < 4; ++i) {
            for (std::size_t j = 0; j < 4; ++j) {
                dx[i] += m.a[i][j] * x[j];
            }
            dx[i] += m.b[i] * delta;
        }
        dx[0] += gb;
        return dx;
    };
    Drive drive;
    std::vector<std::pair<double, double>> scans;  // (scan time, articulation)
    csi::Vec4 x{};
    for (std::size_t i = 0; i + 1 < steering.size(); ++i) {
        const double t = static_cast<double>(i) * h;
        if (i % perSample == 0) {
            const double u = profile.speed[i];
            const double gb = profile.bank[i];
            const auto dx = derivative(truthModel(truth, coupled, u), x, steering[i], gb);
            csi::Sample s;
            s.time = t;
            s.steering = steering[i] + truth.steeringOffset + 0.02 * kDeg * noise.normal();
            s.yawRate = x[1] + truth.yawRateBias + 0.1 * kDeg * noise.normal();
            // The accelerometer reads the specific force: the bank is gravity.
            s.lateralAcceleration = truth.accelerometerScale * (dx[0] - gb + u * x[1]) +
                                    truth.accelerometerBias + 0.05 * noise.normal();
            s.speed = u + 0.02 * noise.normal();
            drive.samples.push_back(s);
        }
        if (coupled && i >= phase && (i - phase) % perScan == 0) {
            scans.emplace_back(t, x[3]);
        }
        const auto m = truthModel(truth, coupled, 0.5 * (profile.speed[i] + profile.speed[i + 1]));
        const double d0 = steering[i];
        const double d1 = steering[i + 1];
        const double dm = 0.5 * (d0 + d1);
        const double g0 = profile.bank[i];
        const double g1 = profile.bank[i + 1];
        const double gm = 0.5 * (g0 + g1);
        const auto k1 = derivative(m, x, d0, g0);
        csi::Vec4 y{};
        for (std::size_t j = 0; j < 4; ++j) y[j] = x[j] + 0.5 * h * k1[j];
        const auto k2 = derivative(m, y, dm, gm);
        for (std::size_t j = 0; j < 4; ++j) y[j] = x[j] + 0.5 * h * k2[j];
        const auto k3 = derivative(m, y, dm, gm);
        for (std::size_t j = 0; j < 4; ++j) y[j] = x[j] + h * k3[j];
        const auto k4 = derivative(m, y, d1, g1);
        for (std::size_t j = 0; j < 4; ++j) {
            x[j] += h / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
        }
    }
    const double last = drive.samples.back().time;
    for (const auto& scan : scans) {
        const double arrival = scan.first + noise.uniform(0.1, 0.4);
        if (arrival <= last) {
            drive.lidar.push_back(
                {arrival, scan.second + truth.lidarOffset + 0.5 * kDeg * noise.normal()});
        }
    }
    std::sort(drive.lidar.begin(), drive.lidar.end(),
              [](const csi::LidarPacket& a, const csi::LidarPacket& b) {
                  return a.arrivalTime < b.arrivalTime;
              });
    return drive;
}

// ---- Scenario ----------------------------------------------------------------

struct Phase {
    csi::VehicleConfiguration configuration{};
    Drive drive;
    double totalMass{};  // > 0: estimates once per second from 30 s on [kg]
};

// 10 % high when it arrives, settling on the true mass.
double totalMassEstimate(double totalMass, double t) {
    return totalMass * (1.0 + 0.10 * std::exp(-(t - 30.0) / 40.0));
}

// Feeds one phase on the identifier clock shifted by `offset`; cycle(time)
// after every sample. stopAfter(): leave early.
template <class Cycle, class Stop>
void feed(csi::PeriodicPsoIdentifier& identifier, const Phase& phase, double offset,
          const Cycle& cycle, const Stop& stopAfter) {
    std::size_t next = 0;
    double nextMass = 30.0;
    bool stopped = false;
    for (std::size_t k = 0; k < phase.drive.samples.size() && !stopped; ++k) {
        const auto& raw = phase.drive.samples[k];
        auto sample = raw;
        sample.time += offset;
        identifier.addSample(sample);
        while (next < phase.drive.lidar.size() && phase.drive.lidar[next].arrivalTime <= raw.time) {
            auto packet = phase.drive.lidar[next++];
            packet.arrivalTime += offset;
            identifier.addLidar(packet);
        }
        if (phase.totalMass > 0.0 && raw.time >= nextMass) {
            identifier.setTotalMass(totalMassEstimate(phase.totalMass, raw.time));
            nextMass += 1.0;
        }
        cycle(sample.time);
        stopped = stopAfter();
    }
}

template <class Cycle>
void feed(csi::PeriodicPsoIdentifier& identifier, const Phase& phase, double offset,
          const Cycle& cycle) {
    feed(identifier, phase, offset, cycle, [] { return false; });
}

double phaseStart(const std::vector<Phase>& phases, std::size_t index) {
    double offset = 0.0;
    for (std::size_t p = 0; p < index; ++p) {
        offset += phases[p].drive.samples.back().time + 60.0;
    }
    return offset;
}

struct Memory {
    bool valid{};
    csi::Vec3 loads{};
    csi::Stiffness stiffness{};
};

struct Trace {
    std::vector<csi::PeriodicPsoUpdate> publications;
    std::vector<csi::PeriodicPsoUpdate> starts;  // first publication of each phase
    std::vector<csi::PeriodicPsoStatus> ends;    // status at the end of each phase
    std::array<Memory, 2> memory{};              // last batch per configuration
    std::vector<std::array<Memory, 2>> memoryAtStart;  // of each phase
    bool massIgnoredAlone{};
    csi::PeriodicPsoUpdate finalStart{};         // the final coupling
    bool finalPublished{};
};

// Alone, coupled with the mass estimate, alone, then coupled once more; a
// 60 s standstill between the phases. cycle(identifier, time) returns the
// publication of one control cycle.
template <class Cycle>
Trace runScenario(const Truth& truth, const std::vector<Phase>& phases,
                  const csi::PeriodicPsoConfig& config, const Cycle& cycle) {
    csi::PeriodicPsoIdentifier identifier(truth.vehicle, phases.front().configuration, config);
    Trace trace;
    const auto step = [&](double now) {
        const auto batches = identifier.status().batches;
        const auto update = cycle(identifier, now);
        if (update) {
            trace.publications.push_back(*update);
        }
        if (identifier.status().batches > batches) {
            const auto c = identifier.status().configuration;
            auto& entry = trace.memory[c == csi::VehicleConfiguration::semitrailer ? 1 : 0];
            entry.valid = true;
            entry.loads = csi::CorneringStiffnessIdentifier::axleLoads(identifier.vehicle(), c);
            entry.stiffness = identifier.status().stiffness;
        }
        return update;
    };
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const double offset = phaseStart(phases, p);
        trace.memoryAtStart.push_back(trace.memory);
        identifier.setConfiguration(phases[p].configuration);
        const auto start = step(offset);
        trace.starts.push_back(start ? *start : csi::PeriodicPsoUpdate{});
        if (p == 2) {
            const auto rejected = identifier.status().rejectedMasses;
            identifier.setTotalMass(40000.0);
            trace.massIgnoredAlone = !step(offset) && identifier.status().semitrailerMass == 0.0 &&
                                     identifier.status().rejectedMasses == rejected;
        }
        feed(identifier, phases[p], offset, [&](double now) { (void)step(now); });
        trace.ends.push_back(identifier.status());
    }
    identifier.setConfiguration(csi::VehicleConfiguration::semitrailer);
    const auto last = step(phaseStart(phases, phases.size()));
    trace.finalPublished = last.has_value();
    trace.finalStart = last ? *last : csi::PeriodicPsoUpdate{};
    return trace;
}

csi::PeriodicPsoConfig testConfig(const Truth& truth) {
    csi::PeriodicPsoConfig config;
    config.yawRateReference = truth.yawRateBias;  // a standstill calibration
    config.segmentLength = 40.0;
    config.batchPeriod = 100.0;
    config.maximumSegments = 10;
    config.direct.particles = 12;
    config.direct.swarmIterations = 40;
    config.direct.stallIterations = 10;
    config.direct.refinementIterations = 6;
    return config;
}

// ---- Checks ------------------------------------------------------------------

void testFoundation(const Truth& truth) {
    std::printf("(S37b), (S37a) and the tractor-alone prior of the header\n");
    csi::Vehicle v = truth.vehicle;
    v.tractorRearGroupRadius = 0.66;
    double worst = 0.0;
    for (const double u : {5.0, 12.0, 20.0, 27.0}) {
        const auto mine = csi::CorneringStiffnessIdentifier::tractorModel(v, truth.alone, u);
        const auto reference = docsTractorModel(v, truth.alone, u);
        for (std::size_t i = 0; i < 2; ++i) {
            for (std::size_t j = 0; j < 2; ++j) {
                worst = std::max(worst, relative(mine.a[i][j], reference.a[i][j]));
            }
            worst = std::max(worst, relative(mine.b[i], reference.b[i]));
        }
    }
    check(worst < 1.0e-12, "largest relative difference of (S37b)", worst, 1.0e-12);
    const auto loads = csi::CorneringStiffnessIdentifier::tractorOnlyAxleLoads(v);
    const double weight = v.m1 * csi::kStiffnessGravity;
    check(relative(loads[0] + loads[1], weight) < 1.0e-12 && loads[2] == 0.0,
          "tractor-alone loads (S37a) add up to m1 g", loads[0] + loads[1], weight);
    const auto prior = csi::buildTractorOnlyPrior(v);
    const double front = loads[0] / (csi::kStiffnessGravity * prior.stiffness.tractorFront);
    check(prior.ok && prior.stiffness.semitrailer == 0.0 &&
              relative(prior.coordinates[0] + prior.coordinates[2], front) < 1.0e-12 &&
              prior.coordinates[1] == 0.0,
          "tractor-alone prior: K_us + l = D1f, no K_ar", prior.coordinates[0] + prior.coordinates[2],
          front);
}

void testScenario(const Truth& truth, const std::vector<Phase>& phases,
                  const csi::PeriodicPsoConfig& config) {
    std::printf("alone, coupled with a total-mass estimate, alone: synchronous poll\n");
    const auto sync = runScenario(truth, phases, config,
                                  [](csi::PeriodicPsoIdentifier& identifier, double now) {
                                      return identifier.poll(now);
                                  });
    const auto tractorPrior = csi::buildTractorOnlyPrior(truth.vehicle, config.prior);
    const auto coupledPrior = csi::buildStiffnessPrior(truth.vehicle, config.prior);
    check(!sync.starts[0].fromBatch && same(sync.starts[0].stiffness, tractorPrior.stiffness),
          "first start value is the tractor-alone prior", sync.starts[0].stiffness.tractorRear,
          tractorPrior.stiffness.tractorRear);

    const auto& alone = sync.ends[0];
    const auto& r1 = alone.lastResult;
    check(alone.collectedSegments >= 4, "straight-start segments detected alone",
          static_cast<double>(alone.collectedSegments), 4.0);
    check(alone.batches >= 2 && alone.failedBatches == 0 && alone.fromBatch,
          "batches run alone and publish", static_cast<double>(alone.batches), 2.0);
    double leadIn = 0.0;
    for (const auto& segment : r1.segments) {
        leadIn = std::max({leadIn, std::abs(segment.leadInSteering) / (0.05 * kDeg),
                           std::abs(segment.leadInYawRate) / (0.1 * kDeg)});
    }
    check(r1.segments.size() >= config.minimumSegments && leadIn < 1.0,
          "segments start straight (lead-in / tolerance)", leadIn, 1.0);
    check(relative(r1.stiffness.tractorFront, truth.alone.tractorFront) < 0.03,
          "alone C1f within 3 %", r1.stiffness.tractorFront, truth.alone.tractorFront);
    check(relative(r1.stiffness.tractorRear, truth.alone.tractorRear) < 0.03,
          "alone C1r within 3 %", r1.stiffness.tractorRear, truth.alone.tractorRear);
    check(r1.stiffness.semitrailer == 0.0 && r1.lidarDelay == 0.0 && r1.lidarOffset == 0.0 &&
              r1.coordinates[1] == 0.0 && r1.normalizedResidual[1] == 0.0 &&
              std::isnan(r1.relativeStd[2]) && std::isnan(r1.coordinateCovariance[1][1]) &&
              r1.relativeStd[1] > 0.0 && r1.coordinateCovariance[2][2] > 0.0,
          "alone: no C2r, delay, lidar or K_ar", r1.relativeStd[1], 0.0);
    check(relative(r1.accelerometerScale, truth.accelerometerScale) < 0.01,
          "alone accelerometer scale in closed form", r1.accelerometerScale,
          truth.accelerometerScale);

    check(!sync.starts[1].fromBatch && same(sync.starts[1].stiffness, coupledPrior.stiffness),
          "coupling starts from the coupled prior", sync.starts[1].stiffness.semitrailer,
          coupledPrior.stiffness.semitrailer);
    const auto& coupled = sync.ends[1];
    const auto& r2 = coupled.lastResult;
    check(alone.gatedBatches == 0 && coupled.gatedBatches >= 1 && coupled.batches > alone.batches &&
              coupled.failedBatches == 0 && coupled.generation == 1,
          "coupled: thin batches gated (1 sigma), later published",
          static_cast<double>(coupled.gatedBatches), 1.0);
    check(coupled.fromBatch && r2.relativeStd[2] <= config.maximumRelativeStd &&
              r2.normalizedResidual[2] <= config.maximumAccelerometerResidual,
          "coupled: the published batch is within the gates", r2.relativeStd[2],
          config.maximumRelativeStd);
    const double nominalTotal = truth.vehicle.m1 + truth.vehicle.m2;
    check(coupled.semitrailerMass > truth.vehicle.m2 &&
              coupled.semitrailerMass < 1.05 * truth.vehicle.m2,
          "applied m2 follows the estimate (S40b)", coupled.semitrailerMass,
          totalMassEstimate(nominalTotal, 1.0e9) - truth.vehicle.m1);
    check(relative(r2.stiffness.tractorFront, truth.coupled.tractorFront) < 0.08,
          "coupled C1f within 8 %", r2.stiffness.tractorFront, truth.coupled.tractorFront);
    check(relative(r2.stiffness.tractorRear, truth.coupled.tractorRear) < 0.08,
          "coupled C1r within 8 %", r2.stiffness.tractorRear, truth.coupled.tractorRear);
    check(relative(r2.stiffness.semitrailer, truth.coupled.semitrailer) < 0.08,
          "coupled C2r within 8 %", r2.stiffness.semitrailer, truth.coupled.semitrailer);
    check(r2.lidarDelay == config.direct.lidarDelay && r2.normalizedResidual[1] > 0.5,
          "coupled batches use the lidar", r2.normalizedResidual[1], 1.0);

    const auto& memory = sync.memoryAtStart[2][0];
    check(memory.valid && !sync.starts[2].fromBatch &&
              relative(sync.starts[2].stiffness.tractorRear, memory.stiffness.tractorRear) < 1.0e-12 &&
              relative(sync.starts[2].stiffness.tractorFront, memory.stiffness.tractorFront) < 1.0e-12,
          "uncoupling restarts from the tractor-alone memory", sync.starts[2].stiffness.tractorRear,
          memory.stiffness.tractorRear);
    check(sync.massIgnoredAlone, "a mass estimate alone is ignored", 0.0, 0.0);
    const auto& again = sync.ends[2];
    check(again.batches > coupled.batches &&
              relative(again.lastResult.stiffness.tractorRear, truth.alone.tractorRear) < 0.03 &&
              relative(again.lastResult.stiffness.tractorFront, truth.alone.tractorFront) < 0.03,
          "alone again: batch within 3 %", again.lastResult.stiffness.tractorRear,
          truth.alone.tractorRear);

    // (S40a): the coupled memory carried from its loads to the nominal ones.
    const auto& remembered = sync.memory[1];
    const auto nominalLoads = csi::CorneringStiffnessIdentifier::axleLoads(truth.vehicle);
    const auto before = csi::priorSlipPerLateralAcceleration(remembered.loads, config.prior);
    const auto after = csi::priorSlipPerLateralAcceleration(nominalLoads, config.prior);
    const double g = csi::kStiffnessGravity;
    const double expectedRear =
        nominalLoads[1] /
        (g * (remembered.loads[1] / (g * remembered.stiffness.tractorRear) * after[1] / before[1]));
    const auto& recoupled = sync.finalStart;
    check(sync.finalPublished && remembered.valid && !recoupled.fromBatch &&
              relative(recoupled.stiffness.tractorRear, expectedRear) < 1.0e-12 &&
              recoupled.stiffness.semitrailer == coupledPrior.stiffness.semitrailer,
          "recoupling: memory carried (S40a), C2r from the prior", recoupled.stiffness.tractorRear,
          expectedRear);
    std::printf("  %zu publications; batches published %zu / %zu / %zu, gated %zu / %zu / %zu;"
                " last C = %.1f / %.1f / %.1f kN/rad\n",
                sync.publications.size(), alone.batches, coupled.batches - alone.batches,
                again.batches - coupled.batches, alone.gatedBatches,
                coupled.gatedBatches - alone.gatedBatches, again.gatedBatches - coupled.gatedBatches,
                r2.stiffness.tractorFront / 1e3, r2.stiffness.tractorRear / 1e3,
                r2.stiffness.semitrailer / 1e3);

    std::printf("the same with the batches on a worker thread\n");
    const auto async = runScenario(
        truth, phases, config, [](csi::PeriodicPsoIdentifier& identifier, double now) {
            if (auto job = identifier.takeJob()) {
                csi::PeriodicPsoOutcome outcome;
                std::thread worker(
                    [&outcome, &job] { outcome = csi::PeriodicPsoIdentifier::runJob(*job); });
                worker.join();
                identifier.handBack(outcome);
            }
            return identifier.publish(now);
        });
    bool identical = async.publications.size() == sync.publications.size();
    for (std::size_t i = 0; i < sync.publications.size() && identical; ++i) {
        const auto& a = async.publications[i];
        const auto& s = sync.publications[i];
        identical = a.time == s.time && a.configuration == s.configuration &&
                    a.fromBatch == s.fromBatch && same(a.stiffness, s.stiffness);
    }
    check(identical && async.ends[2].batches == again.batches &&
              async.ends[2].discardedBatches == 0,
          "asynchronous publications bitwise identical", static_cast<double>(async.publications.size()),
          static_cast<double>(sync.publications.size()));
}

// Takes the first due job of `phase` without running it.
std::optional<csi::PeriodicPsoJob> firstJob(csi::PeriodicPsoIdentifier& identifier,
                                            const Phase& phase) {
    std::optional<csi::PeriodicPsoJob> job;
    feed(
        identifier, phase, 0.0,
        [&](double now) {
            job = identifier.takeJob();
            (void)identifier.publish(now);
        },
        [&] { return job.has_value(); });
    return job;
}

csi::PeriodicPsoOutcome runOnThread(const csi::PeriodicPsoJob& job) {
    csi::PeriodicPsoOutcome outcome;
    std::thread worker([&outcome, &job] { outcome = csi::PeriodicPsoIdentifier::runJob(job); });
    worker.join();
    return outcome;
}

void testAsynchronous(const Truth& truth, const std::vector<Phase>& phases,
                      const csi::PeriodicPsoConfig& config) {
    std::printf("asynchronous hand-back: stale outcomes, load change, failure\n");
    const auto alone = csi::VehicleConfiguration::tractorOnly;
    const auto coupled = csi::VehicleConfiguration::semitrailer;
    const auto coupledPrior = csi::buildStiffnessPrior(truth.vehicle, config.prior);
    {
        csi::PeriodicPsoIdentifier identifier(truth.vehicle, alone, config);
        const auto job = firstJob(identifier, phases[0]);
        identifier.setConfiguration(coupled);
        identifier.handBack(runOnThread(*job));
        const auto update = identifier.publish(1000.0);
        check(job && identifier.status().discardedBatches == 1 && identifier.status().batches == 0 &&
                  update && !update->fromBatch && same(update->stiffness, coupledPrior.stiffness),
              "outcome from before a coupling change discarded",
              static_cast<double>(identifier.status().discardedBatches), 1.0);
    }
    {
        csi::PeriodicPsoIdentifier identifier(truth.vehicle, coupled, config);
        const auto job = firstJob(identifier, phases[1]);
        const auto generation = identifier.status().generation;
        identifier.setTotalMass(1.5 * phases[1].totalMass);  // a loading event
        const auto reset = identifier.status().storedSegments == 0 &&
                           identifier.status().generation == generation + 1;
        identifier.handBack(runOnThread(*job));
        check(job && reset && identifier.status().discardedBatches == 1 &&
                  identifier.status().batches == 0 && !identifier.status().fromBatch,
              "payload reset: segments dropped, outcome discarded",
              static_cast<double>(identifier.status().discardedBatches), 1.0);
    }
    for (const bool open : {false, true}) {
        // The first coupled batch (3 segments) fails the 1 sigma gate; with
        // the gate open the same outcome is carried to the loads of a mass
        // estimate applied while it ran (S40).
        auto settings = config;
        if (open) {
            settings.maximumRelativeStd = std::numeric_limits<double>::infinity();
        }
        csi::PeriodicPsoIdentifier identifier(truth.vehicle, coupled, settings);
        const auto job = firstJob(identifier, phases[1]);
        const auto applied = identifier.vehicle().m2;
        identifier.setTotalMass(truth.vehicle.m1 + 1.1 * applied);  // +10 %: no reset
        const auto loads = csi::CorneringStiffnessIdentifier::axleLoads(identifier.vehicle());
        const auto startValue = identifier.status().stiffness;
        const auto outcome = runOnThread(*job);
        identifier.handBack(outcome);
        const auto& s = identifier.status();
        if (open) {
            const auto before = csi::priorSlipPerLateralAcceleration(job->loads, config.prior);
            const auto after = csi::priorSlipPerLateralAcceleration(loads, config.prior);
            const double g = csi::kStiffnessGravity;
            const auto& c = outcome.result.stiffness;
            const double expectedRear =
                loads[1] / (g * job->loads[1] / (g * c.tractorRear) * after[1] / before[1]);
            const double expectedSemitrailer =
                loads[2] / (g * job->loads[2] / (g * c.semitrailer) * after[2] / before[2]);
            check(job && outcome.result.ok && s.batches == 1 && s.fromBatch && s.generation == 0 &&
                      relative(s.stiffness.tractorRear, expectedRear) < 1.0e-12 &&
                      relative(s.stiffness.semitrailer, expectedSemitrailer) < 1.0e-12 &&
                      relative(s.stiffness.semitrailer, c.semitrailer) > 0.01,
                  "result carried to the new loads (S40)", s.stiffness.semitrailer,
                  expectedSemitrailer);
        } else {
            check(job && outcome.result.ok && s.gatedBatches == 1 && s.batches == 0 &&
                      !s.fromBatch && same(s.stiffness, startValue) &&
                      s.lastResult.relativeStd[2] > settings.maximumRelativeStd,
                  "gated before the carry: nothing published", s.lastResult.relativeStd[2],
                  settings.maximumRelativeStd);
        }
    }
    {
        // Two jobs taken in turn, handed back in reverse order.
        csi::PeriodicPsoIdentifier identifier(truth.vehicle, alone, config);
        std::vector<csi::PeriodicPsoJob> jobs;
        feed(
            identifier, phases[0], 0.0,
            [&](double now) {
                if (auto job = identifier.takeJob()) {
                    jobs.push_back(std::move(*job));
                }
                (void)identifier.publish(now);
            },
            [&] { return jobs.size() == 2; });
        bool reversed = jobs.size() == 2;
        if (reversed) {
            const auto newer = runOnThread(jobs[1]);
            identifier.handBack(newer);
            identifier.handBack(runOnThread(jobs[0]));
            reversed = newer.result.ok && identifier.status().batches == 1 &&
                       identifier.status().discardedBatches == 1 &&
                       identifier.status().stiffness.tractorRear == newer.result.stiffness.tractorRear;
        }
        check(reversed, "outcome older than one handed back discarded",
              static_cast<double>(identifier.status().discardedBatches), 1.0);
    }
    {
        // Coupled data without lidar: every batch fails in the data check.
        csi::PeriodicPsoIdentifier identifier(truth.vehicle, coupled, config);
        Phase blind = phases[1];
        blind.drive.lidar.clear();
        std::vector<csi::PeriodicPsoUpdate> updates;
        feed(identifier, blind, 0.0, [&](double now) {
            if (const auto update = identifier.poll(now)) {
                updates.push_back(*update);
            }
        });
        bool startValues = !updates.empty();
        for (const auto& update : updates) {
            startValues = startValues && !update.fromBatch;
        }
        const auto& s = identifier.status();
        check(s.failedBatches >= 1 && s.batches == 0 && startValues &&
                  same(s.stiffness, updates.back().stiffness) &&
                  s.lastFailure.find("lidar") != std::string::npos,
              "failed batch keeps the published value", static_cast<double>(s.failedBatches), 1.0);
    }
}

void testGates(const Truth& truth, const Phase& banked, const csi::PeriodicPsoConfig& config) {
    std::printf("result gates: batches on a banked road are biased and kept out\n");
    const auto alone = csi::VehicleConfiguration::tractorOnly;
    const auto prior = csi::buildTractorOnlyPrior(truth.vehicle, config.prior).stiffness;
    csi::PeriodicPsoIdentifier gated(truth.vehicle, alone, config);
    feed(gated, banked, 0.0, [&](double now) { (void)gated.poll(now); });
    const auto& s = gated.status();
    const auto& r = s.lastResult;
    check(s.gatedBatches >= 1 && s.batches == 0 && s.failedBatches == 0 && !s.fromBatch &&
              same(s.stiffness, prior),
          "banked: every batch gated, the prior stays", static_cast<double>(s.gatedBatches), 1.0);
    check(r.ok && r.normalizedResidual[2] > config.maximumAccelerometerResidual &&
              r.relativeStd[0] <= config.maximumRelativeStd &&
              r.relativeStd[1] <= config.maximumRelativeStd,
          "banked: accelerometer residual above its gate", r.normalizedResidual[2],
          config.maximumAccelerometerResidual);
    gated.setConfiguration(csi::VehicleConfiguration::semitrailer);
    gated.setConfiguration(alone);
    const auto restart = gated.poll(1.0e4);
    check(restart && !restart->fromBatch && same(restart->stiffness, prior),
          "a gated result is not remembered", restart ? restart->stiffness.tractorRear : 0.0,
          prior.tractorRear);

    auto open = config;
    open.maximumAccelerometerResidual = std::numeric_limits<double>::infinity();
    csi::PeriodicPsoIdentifier ungated(truth.vehicle, alone, open);
    feed(ungated, banked, 0.0, [&](double now) { (void)ungated.poll(now); });
    const auto& biased = ungated.status().stiffness;
    const double bias = std::max(relative(biased.tractorFront, truth.alone.tractorFront),
                                 relative(biased.tractorRear, truth.alone.tractorRear));
    check(ungated.status().batches == s.gatedBatches && ungated.status().gatedBatches == 0 &&
              bias > 0.03,
          "gate open: the same batches published, biased", bias, 0.03);

    auto bad = config;
    bad.maximumRelativeStd = 0.0;
    bad.maximumAccelerometerResidual = std::numeric_limits<double>::quiet_NaN();
    const csi::PeriodicPsoIdentifier invalid(truth.vehicle, alone, bad);
    const auto& error = invalid.validationError();
    check(error.find("maximumRelativeStd") != std::string::npos &&
              error.find("maximumAccelerometerResidual") != std::string::npos &&
              csi::PeriodicPsoIdentifier(truth.vehicle, alone, open).validationError().empty(),
          "gate limits must be > 0, infinity disables", 0.0, 0.0);
}

void testInvalidInput(const Truth& truth, const std::vector<Phase>& phases,
                      const csi::PeriodicPsoConfig& config) {
    std::printf("invalid input is rejected and counted, not thrown\n");
    const auto alone = csi::VehicleConfiguration::tractorOnly;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    bool threw = false;
    try {
        csi::PeriodicPsoIdentifier identifier(truth.vehicle, alone, config);
        (void)identifier.poll(0.0);
        identifier.addSample({1.0, 0.0, 0.0, 0.0, 15.0});
        identifier.addSample({1.05, nan, 0.0, 0.0, 15.0});
        identifier.addSample({0.5, 0.0, 0.0, 0.0, 15.0});
        identifier.addSample({std::numeric_limits<double>::infinity(), 0.0, 0.0, 0.0, 15.0});
        identifier.addSample({1.05, 0.0, 0.0, 0.0, 15.0});
        identifier.addLidar({nan, 0.0});
        identifier.addLidar({1.0, 0.0});
        identifier.setTotalMass(nan);
        identifier.setTotalMass(0.0);
        identifier.setTotalMass(-5.0);
        const auto& s = identifier.status();
        check(s.rejectedSamples == 3, "non-finite or earlier samples rejected",
              static_cast<double>(s.rejectedSamples), 3.0);
        check(s.rejectedPackets == 1, "non-finite lidar packet rejected",
              static_cast<double>(s.rejectedPackets), 1.0);
        check(s.rejectedMasses == 3, "non-finite or non-positive masses rejected",
              static_cast<double>(s.rejectedMasses), 3.0);
        check(!identifier.poll(1.1), "rejected input publishes nothing", 0.0, 0.0);

        // The sample 4 s into the first straight run arrives twice; after a
        // configuration change one earlier than the last arrives.
        Phase doubled = phases[0];
        const auto repeat = doubled.drive.samples[80];
        doubled.drive.samples.insert(doubled.drive.samples.begin() + 81, repeat);
        csi::PeriodicPsoIdentifier strict(truth.vehicle, alone, config);
        feed(strict, doubled, 0.0, [&](double now) { (void)strict.poll(now); });
        const auto batchesBefore = strict.status().batches;
        const double lastTime = doubled.drive.samples.back().time;
        strict.setConfiguration(csi::VehicleConfiguration::semitrailer);
        strict.setConfiguration(alone);
        strict.addSample({lastTime - 1.0, 0.0, 0.0, 0.0, 15.0});
        feed(strict, phases[2], lastTime + 60.0, [&](double now) { (void)strict.poll(now); });
        const auto& t = strict.status();
        check(t.rejectedSamples == 2 && t.failedBatches == 0 && batchesBefore >= 1 &&
                  t.batches > batchesBefore,
              "repeated or earlier times rejected, no batch fails",
              static_cast<double>(t.rejectedSamples), 2.0);

        auto badConfig = config;
        badConfig.minimumSegments = 0;
        csi::PeriodicPsoIdentifier invalid(truth.vehicle, alone, badConfig);
        invalid.addSample({1.0, nan, 0.0, 0.0, 15.0});
        invalid.setTotalMass(nan);
        check(invalid.validationError().find("minimumSegments") != std::string::npos &&
                  !invalid.poll(0.0) && !invalid.takeJob() &&
                  invalid.status().rejectedSamples == 0,
              "invalid configuration reported, nothing published", 0.0, 0.0);
        csi::Vehicle noSemitrailer = truth.vehicle;
        noSemitrailer.m2 = nan;
        const csi::PeriodicPsoIdentifier unusable(noSemitrailer, alone, config);
        check(unusable.validationError().find("m2") != std::string::npos,
              "both configurations must be representable", 0.0, 0.0);
        auto badPrior = config;
        badPrior.prior.tractorRear.tyres = 0;
        const csi::PeriodicPsoIdentifier noPrior(truth.vehicle, alone, badPrior);
        check(noPrior.validationError().find("tyres") != std::string::npos,
              "invalid tyre data reported", 0.0, 0.0);

        // Alone the offline class ignores the semitrailer fields and the lidar.
        csi::Vehicle tractor = truth.vehicle;
        tractor.m2 = nan;
        tractor.d1 = -1.0;
        const csi::CorneringStiffnessIdentifier offline(tractor, alone, config.direct);
        csi::Segment segment;
        for (const auto& sample : phases[0].drive.samples) {
            if (sample.time < 36.0) {
                segment.samples.push_back(sample);
            }
        }
        segment.lidar.push_back({nan, nan});
        const auto r = offline.identify({segment});
        check(offline.validationError().empty() && r.ok && r.stiffness.semitrailer == 0.0,
              "alone: semitrailer fields and lidar not used", r.ok ? 1.0 : 0.0, 1.0);
        const auto none = csi::CorneringStiffnessIdentifier(truth.vehicle, alone).identify({});
        check(!none.ok && none.message.find("no segments") != std::string::npos,
              "alone: no segments reported", 0.0, 0.0);
    } catch (...) {
        threw = true;
    }
    check(!threw, "no exception escaped", threw ? 1.0 : 0.0, 0.0);
}

}  // namespace

int main() {
    const Truth truth;
    Noise noise(2027);
    std::vector<Phase> phases(3);
    const std::array<std::size_t, 3> blocks{8, 12, 5};
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const bool coupled = p == 1;
        phases[p].configuration =
            coupled ? csi::VehicleConfiguration::semitrailer : csi::VehicleConfiguration::tractorOnly;
        phases[p].drive = simulate(truth, coupled, phaseProfile(blocks[p], false, noise), noise);
        phases[p].totalMass = coupled ? truth.vehicle.m1 + truth.vehicle.m2 : 0.0;
    }
    Phase banked;
    banked.configuration = csi::VehicleConfiguration::tractorOnly;
    banked.drive = simulate(truth, false, phaseProfile(6, true, noise), noise);
    const auto config = testConfig(truth);
    testFoundation(truth);
    testInvalidInput(truth, phases, config);
    testScenario(truth, phases, config);
    testGates(truth, banked, config);
    testAsynchronous(truth, phases, config);
    if (failures == 0) {
        std::printf("All periodic PSO identifier checks passed.\n");
    } else {
        std::printf("%d periodic PSO identifier checks FAILED.\n", failures);
    }
    return failures == 0 ? 0 : 1;
}
