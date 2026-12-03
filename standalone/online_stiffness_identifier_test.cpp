// Self-contained test of online_stiffness_identifier.hpp (C++17 standard
// library only, docs/5 chapter 9). One tractor drives alone, coupled with a
// semitrailer under a total-mass estimate, alone again and coupled with a
// heavier payload. (S37b) and (K27) are integrated by RK4 with a road-bank
// field, the steering holding the intended curvature on the bank, and sampled
// like the real sensors (offsets, noise, an accelerometer scale and bias, the
// bank in the specific force, lidar delays of 100-400 ms known by arrival
// only); the true tyres differ from the generic prior.
//  1. the first publications are the tyre-data prior;
//  2. regression and window solves move the estimate toward the truth;
//  3. every publication but a restart moves each axle by at most 5 %;
//  4. uncoupling restarts from the memory (S40a); memory export and import;
//  5. the asynchronous path reproduces poll() bit for bit when outcomes come
//     back before the next evaluation, stale outcomes are discarded;
//  6. invalid input is rejected and counted, nothing is thrown.
// Exit code 0 when every check passes. An optional argument replaces the
// noise seed (the tolerances hold with margin for other seeds too).
#include "online_stiffness_identifier.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

constexpr double kDeg = 0.017453292519943295;
constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = csi::kStiffnessGravity;

int failures = 0;

void check(bool passed, const char* what, double value, double reference) {
    std::printf("  %-56s %s  (%.6g, reference %.6g)\n", what, passed ? "ok  " : "FAIL", value,
                reference);
    failures += passed ? 0 : 1;
}

double relative(double value, double reference) { return std::abs(value / reference - 1.0); }

bool same(const csi::Stiffness& a, const csi::Stiffness& b) {
    return a.tractorFront == b.tractorFront && a.tractorRear == b.tractorRear &&
           a.semitrailer == b.semitrailer;
}

bool sameUpdate(const csi::OnlineIdentifierUpdate& a, const csi::OnlineIdentifierUpdate& b) {
    return a.time == b.time && a.configuration == b.configuration &&
           same(a.stiffness, b.stiffness) && a.coordinates == b.coordinates &&
           a.steadyStateUsed == b.steadyStateUsed && a.windowUsed == b.windowUsed &&
           a.restarted == b.restarted;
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

// ---- Truth: (S37b) alone, (K27) coupled, true tyres ------------------------------

struct Truth {
    csi::Vehicle vehicle{8000.0, 25000.0, 1.5, 2.5, 2.5, 18000.0, 140000.0, 4.0, 3.0, 0.0, 1.0696};
    // (B1) with coefficients and load sensitivities unlike the generic prior.
    csi::StiffnessPriorConfig tyres{{2, 36000.0, 6.1, -0.15},
                                    {4, 33000.0, 6.2, -0.25},
                                    {6, 44000.0, 5.3, -0.25},
                                    {},
                                    0.25};
    double steeringOffset{0.12 * kDeg};
    double yawRateBias{0.15 * kDeg};
    double lidarOffset{0.3 * kDeg};
    double accelerometerScale{1.0589};
    double accelerometerBias{0.04};
};

// The vehicle with the semitrailer mass m2, the inertia scaled with it (S40b).
csi::Vehicle withPayload(const csi::Vehicle& nominal, double m2) {
    csi::Vehicle v = nominal;
    v.m2 = m2;
    v.i2 = nominal.i2 * m2 / nominal.m2;
    return v;
}

// m2 = 0: the tractor alone.
csi::Stiffness trueStiffness(const Truth& truth, double m2) {
    return m2 > 0.0
               ? csi::buildStiffnessPrior(withPayload(truth.vehicle, m2), truth.tyres).stiffness
               : csi::buildTractorOnlyPrior(truth.vehicle, truth.tyres).stiffness;
}

// Four states either way; alone r2 and phi stay zero.
csi::LinearModel truthModel(const csi::Vehicle& v, const csi::Stiffness& c, bool coupled,
                            double u) {
    csi::LinearModel m;
    if (coupled) {
        m = csi::CorneringStiffnessIdentifier::model(v, c, u);
    } else {
        const auto t = csi::CorneringStiffnessIdentifier::tractorModel(v, c, u);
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
// zero: staircase, pseudo-random steer, sine steer, or a steady curve to the
// side `sign`. [m/s^2]
std::vector<double> manoeuvre(std::size_t kind, double sign, double step, Noise& noise) {
    const double duration = 30.0;
    const auto count = static_cast<std::size_t>(std::lround(duration / step));
    std::vector<double> out(count);
    if (kind == 3) {
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            out[i] = sign * 1.5 * std::min(blend(t / 3.0), blend((duration - t) / 3.0));
        }
    } else if (kind == 0) {
        const std::array<double, 6> levels{0.7, 1.4, 0.0, -0.7, -1.4, 0.0};
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            const auto stage = std::min(static_cast<std::size_t>(t / 5.0), levels.size() - 1);
            const double level = stage == 0 ? 0.0 : levels[stage - 1];
            out[i] = level + (levels[stage] - level) *
                                 blend((t - 5.0 * static_cast<double>(stage)) / 2.0);
        }
    } else if (kind == 1) {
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
    } else {
        const double frequency = 0.3;
        const double fade = 0.5 / frequency;
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            out[i] = 1.5 * std::min(blend(t / fade), blend((duration - t) / fade)) *
                     std::sin(2.0 * kPi * frequency * t);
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

// Blocks of 6 s straight running, during which the speed moves to the block's
// and the crossfall changes side (2 %), and a 30 s manoeuvre with a
// superelevation of 2.5 % per 1.4 m/s^2 of its target lateral acceleration on
// top; 6 s straight at the end.
Profile phaseProfile(std::size_t blocks, Noise& noise) {
    const std::array<double, 5> speeds{14.0, 18.0, 22.0, 16.0, 20.0};
    Profile p;
    const auto straight = static_cast<std::size_t>(std::lround(6.0 / p.step));
    double speed = speeds[0];
    double crossfall = 0.02;
    for (std::size_t b = 0; b <= blocks; ++b) {
        const double target = b < blocks ? speeds[b % speeds.size()] : speed;
        const double nextCrossfall = -crossfall;
        for (std::size_t i = 0; i < straight; ++i) {
            const double t = static_cast<double>(i) * p.step;
            p.speed.push_back(speed + (target - speed) * blend(t / 4.0));
            p.lateral.push_back(0.0);
            p.bank.push_back(kGravity * (crossfall + (nextCrossfall - crossfall) * blend(t / 4.0)));
        }
        speed = target;
        crossfall = nextCrossfall;
        if (b < blocks) {
            const double sign = (b / 4) % 2 == 0 ? 1.0 : -1.0;
            for (const double lateral : manoeuvre(b % 4, sign, p.step, noise)) {
                p.speed.push_back(speed);
                p.lateral.push_back(lateral);
                p.bank.push_back(kGravity * (crossfall + 0.025 * lateral / 1.4));
            }
        }
    }
    return p;
}

struct Drive {
    std::vector<csi::Sample> samples;     // 20 Hz
    std::vector<csi::LidarPacket> lidar;  // 10 Hz, in arrival order
};

// RK4 at the profile step with the model at the mid-step speed, steering and
// bank linear inside the step.
Drive simulate(const Truth& truth, const csi::Vehicle& vehicle, const csi::Stiffness& stiffness,
               bool coupled, const Profile& profile, Noise& noise) {
    const double h = profile.step;
    const std::size_t perSample = 25;
    const std::size_t perScan = 50;
    const auto phase = static_cast<std::size_t>(noise.uniform() * static_cast<double>(perScan));
    std::vector<double> steering(profile.speed.size());
    for (std::size_t i = 0; i < steering.size(); ++i) {
        const double u = profile.speed[i];
        steering[i] = steadySteering(truthModel(vehicle, stiffness, coupled, u), coupled, u,
                                     profile.lateral[i], profile.bank[i]);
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
            const auto dx = derivative(truthModel(vehicle, stiffness, coupled, u), x, steering[i],
                                       profile.bank[i]);
            csi::Sample s;
            s.time = t;
            s.steering = steering[i] + truth.steeringOffset + 0.02 * kDeg * noise.normal();
            s.yawRate = x[1] + truth.yawRateBias + 0.1 * kDeg * noise.normal();
            // The accelerometer reads the specific force: the bank is gravity.
            s.lateralAcceleration =
                truth.accelerometerScale * (dx[0] - profile.bank[i] + u * x[1]) +
                truth.accelerometerBias + 0.05 * noise.normal();
            s.speed = u + 0.02 * noise.normal();
            drive.samples.push_back(s);
        }
        if (coupled && i >= phase && (i - phase) % perScan == 0) {
            scans.emplace_back(t, x[3]);
        }
        const auto m = truthModel(vehicle, stiffness, coupled,
                                  0.5 * (profile.speed[i] + profile.speed[i + 1]));
        const double d0 = steering[i];
        const double d1 = steering[i + 1];
        const double dm = 0.5 * (d0 + d1);
        const double g0 = profile.bank[i];
        const double g1 = profile.bank[i + 1];
        const double gm = 0.5 * (g0 + g1);
        const auto k1 = derivative(m, x, d0, g0);
        csi::Vec4 y{};
        for (std::size_t j = 0; j < 4; ++j) {
            y[j] = x[j] + 0.5 * h * k1[j];
        }
        const auto k2 = derivative(m, y, dm, gm);
        for (std::size_t j = 0; j < 4; ++j) {
            y[j] = x[j] + 0.5 * h * k2[j];
        }
        const auto k3 = derivative(m, y, dm, gm);
        for (std::size_t j = 0; j < 4; ++j) {
            y[j] = x[j] + h * k3[j];
        }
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
    double semitrailerMass{};  // true m2; 0 alone [kg]
    csi::Stiffness truth{};
    Drive drive;
};

// 12 % high when it arrives 30 s after the coupling, settling on the truth.
double totalMassEstimate(double totalMass, double t) {
    return totalMass * (1.0 + 0.12 * std::exp(-(t - 30.0) / 40.0));
}

double phaseStart(const std::vector<Phase>& phases, std::size_t index) {
    double offset = 0.0;
    for (std::size_t p = 0; p < index; ++p) {
        offset += phases[p].drive.samples.back().time + 60.0;
    }
    return offset;
}

// Feeds one phase on the identifier clock shifted by `offset`; cycle(time)
// after every sample, until stopAfter() returns true.
template <class Cycle, class Stop>
void feed(csi::OnlineStiffnessIdentifier& identifier, const Phase& phase, double offset,
          double tractorMass, const Cycle& cycle, const Stop& stopAfter) {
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
        if (phase.semitrailerMass > 0.0 && raw.time >= nextMass) {
            identifier.setTotalMass(
                totalMassEstimate(tractorMass + phase.semitrailerMass, raw.time));
            nextMass += 1.0;
        }
        cycle(sample.time);
        stopped = stopAfter();
    }
}

template <class Cycle>
void feed(csi::OnlineStiffnessIdentifier& identifier, const Phase& phase, double offset,
          double tractorMass, const Cycle& cycle) {
    feed(identifier, phase, offset, tractorMass, cycle, [] { return false; });
}

struct Trace {
    std::vector<csi::OnlineIdentifierUpdate> publications;
    std::vector<std::size_t> phaseFirst;              // index of each phase's first publication
    std::vector<csi::OnlineIdentifierStatus> ends;    // status at the end of each phase
    std::vector<csi::OnlineIdentifierMemory> before;  // memory() before each phase's switch
    csi::OnlineIdentifierMemory atEnd;
};

// cycle(identifier, time) returns the publication of one control cycle;
// finish(identifier) runs at the end of each phase.
template <class Cycle, class Finish>
Trace runScenario(const Truth& truth, const std::vector<Phase>& phases,
                  const csi::OnlineIdentifierConfig& config, const Cycle& cycle,
                  const Finish& finish) {
    csi::OnlineStiffnessIdentifier identifier(truth.vehicle, phases.front().configuration, config);
    Trace trace;
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const double offset = phaseStart(phases, p);
        trace.before.push_back(identifier.memory());
        identifier.setConfiguration(phases[p].configuration);
        trace.phaseFirst.push_back(trace.publications.size());
        feed(identifier, phases[p], offset, truth.vehicle.m1, [&](double now) {
            const auto update = cycle(identifier, now);
            if (update) {
                trace.publications.push_back(*update);
            }
        });
        finish(identifier);
        trace.ends.push_back(identifier.status());
    }
    trace.atEnd = identifier.memory();
    return trace;
}

csi::OnlineIdentifierConfig testConfig(const Truth& truth) {
    csi::OnlineIdentifierConfig config;
    // Standstill gyro calibration at every start (section 9.8).
    config.gradient.yawRateBias = truth.yawRateBias;
    config.prediction.initialOffsets[1] = truth.yawRateBias;
    config.prediction.yawRateBiasStd = 0.02 * kDeg;
    return config;
}

std::optional<csi::OnlineIdentifierUpdate> pollCycle(csi::OnlineStiffnessIdentifier& identifier,
                                                     double now) {
    return identifier.poll(now);
}

csi::OnlineWindowOutcome runOnThread(const csi::OnlineWindowJob& job) {
    csi::OnlineWindowOutcome outcome;
    std::thread worker([&outcome, &job] { outcome = csi::OnlineStiffnessIdentifier::runJob(job); });
    worker.join();
    return outcome;
}

// ---- Checks ------------------------------------------------------------------

// Relative error per axle; the semitrailer's zero alone.
std::array<double, 3> axleErrors(const csi::Stiffness& value, const Phase& phase) {
    const bool coupled = phase.configuration == csi::VehicleConfiguration::semitrailer;
    return {relative(value.tractorFront, phase.truth.tractorFront),
            relative(value.tractorRear, phase.truth.tractorRear),
            coupled ? relative(value.semitrailer, phase.truth.semitrailer) : 0.0};
}

double worstOf(const std::array<double, 3>& errors) {
    return std::max({errors[0], errors[1], errors[2]});
}

void testScenario(const Truth& truth, const std::vector<Phase>& phases,
                  const csi::OnlineIdentifierConfig& config) {
    std::printf("alone, coupled with a total-mass estimate, alone, coupled heavier: poll()\n");
    const auto sync = runScenario(truth, phases, config, pollCycle, [](auto&) {});
    const auto tractorPrior = csi::buildTractorOnlyPrior(truth.vehicle, config.prior).stiffness;
    const auto coupledPrior = csi::buildStiffnessPrior(truth.vehicle, config.prior).stiffness;
    // Window solves and accepted ones within phase p.
    const auto solves = [&sync](std::size_t p) {
        return sync.ends[p].windowSolves - (p > 0 ? sync.ends[p - 1].windowSolves : 0);
    };
    const auto accepted = [&sync](std::size_t p) {
        return sync.ends[p].windowAccepted - (p > 0 ? sync.ends[p - 1].windowAccepted : 0);
    };

    const auto& first = sync.publications.front();
    check(first.restarted && !first.steadyStateUsed && !first.windowUsed && first.time == 0.0 &&
              relative(first.stiffness.tractorFront, tractorPrior.tractorFront) < 1.0e-12 &&
              relative(first.stiffness.tractorRear, tractorPrior.tractorRear) < 1.0e-12 &&
              first.stiffness.semitrailer == 0.0,
          "first publication is the tractor-alone prior", first.stiffness.tractorRear,
          tractorPrior.tractorRear);
    const auto& coupling = sync.publications[sync.phaseFirst[1]];
    check(coupling.restarted && coupling.configuration == csi::VehicleConfiguration::semitrailer &&
              relative(coupling.stiffness.semitrailer, coupledPrior.semitrailer) < 1.0e-12,
          "coupling: C2r starts from the coupled prior", coupling.stiffness.semitrailer,
          coupledPrior.semitrailer);

    // Toward the truth: the prior's error and the published one per axle.
    const char* names[4] = {"alone", "coupled 18 t", "alone again", "coupled 26 t"};
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const bool coupled = phases[p].configuration == csi::VehicleConfiguration::semitrailer;
        const auto loaded = withPayload(truth.vehicle, phases[p].semitrailerMass);
        const auto prior =
            coupled ? csi::buildStiffnessPrior(loaded, config.prior).stiffness : tractorPrior;
        const auto priorError = axleErrors(prior, phases[p]);
        const auto error = axleErrors(sync.ends[p].stiffness, phases[p]);
        std::printf("  %s: prior error %.1f / %.1f / %.1f %%, published %.1f / %.1f / %.1f %%, "
                    "windows %zu / %zu\n",
                    names[p], 100.0 * priorError[0], 100.0 * priorError[1], 100.0 * priorError[2],
                    100.0 * error[0], 100.0 * error[1], 100.0 * error[2], accepted(p), solves(p));
        const std::string what =
            std::string(names[p]) + ": worst axle error below 6 % and 0.6 prior";
        check(worstOf(error) < 0.06 && worstOf(error) < 0.6 * worstOf(priorError), what.c_str(),
              worstOf(error), worstOf(priorError));
    }
    // A converged estimate need not publish again (minimumRelativeChange),
    // so regression and windows are read from the status.
    bool regression = true;
    bool windows = true;
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const auto& gradients = sync.ends[p].gradients;
        regression = regression && gradients.steering.valid &&
                     (phases[p].configuration == csi::VehicleConfiguration::tractorOnly ||
                      gradients.articulation.valid);
        windows = windows && accepted(p) > 0 && solves(p) > accepted(p);
    }
    check(regression && windows, "every phase: regression fit, windows kept and rejected",
          static_cast<double>(sync.ends.back().windowAccepted),
          static_cast<double>(sync.ends.back().windowSolves));
    const auto& coupledEnd = sync.ends[1];
    check(coupledEnd.payloadChanges >= 2 &&
              relative(coupledEnd.semitrailerMass, phases[1].semitrailerMass) < 0.06 &&
              sync.ends[3].payloadChanges > coupledEnd.payloadChanges &&
              relative(sync.ends[3].semitrailerMass, phases[3].semitrailerMass) < 0.06,
          "applied m2 follows the total-mass estimate (S40b)", sync.ends[3].semitrailerMass,
          phases[3].semitrailerMass);

    // Rate limit: at most maximumRelativeStep per axle except at restarts.
    double largestStep = 0.0;
    for (std::size_t k = 1; k < sync.publications.size(); ++k) {
        const auto& a = sync.publications[k - 1];
        const auto& b = sync.publications[k];
        if (!b.restarted) {
            largestStep = std::max({largestStep,
                                    relative(b.stiffness.tractorFront, a.stiffness.tractorFront),
                                    relative(b.stiffness.tractorRear, a.stiffness.tractorRear)});
            if (b.configuration == csi::VehicleConfiguration::semitrailer) {
                largestStep = std::max(largestStep,
                                       relative(b.stiffness.semitrailer, a.stiffness.semitrailer));
            }
        }
    }
    check(largestStep <= config.maximumRelativeStep * (1.0 + 1.0e-12),
          "largest step between publications (not restarts)", largestStep,
          config.maximumRelativeStep);

    // Uncoupling: same tractor-alone loads, so the start is exactly the
    // remembered D1f, D1r (S40a with a unit ratio).
    const auto& remembered = sync.before[2].tractorOnly;
    const auto aloneLoads = csi::CorneringStiffnessIdentifier::tractorOnlyAxleLoads(truth.vehicle);
    const auto& uncoupled = sync.publications[sync.phaseFirst[2]];
    check(remembered.valid && uncoupled.restarted &&
              relative(uncoupled.stiffness.tractorFront,
                       aloneLoads[0] / (kGravity * remembered.slip[0])) < 1.0e-12 &&
              relative(uncoupled.stiffness.tractorRear,
                       aloneLoads[1] / (kGravity * remembered.slip[1])) < 1.0e-12,
          "uncoupling restarts from the tractor-alone memory", uncoupled.stiffness.tractorRear,
          aloneLoads[1] / (kGravity * remembered.slip[1]));
    // Coupling again: the coupled memory carried to the nominal loads, C2r
    // from the prior.
    const auto& coupledMemory = sync.before[3].semitrailer;
    const auto nominalLoads = csi::CorneringStiffnessIdentifier::axleLoads(truth.vehicle);
    const auto before = csi::priorSlipPerLateralAcceleration(coupledMemory.loads, config.prior);
    const auto after = csi::priorSlipPerLateralAcceleration(nominalLoads, config.prior);
    const double expectedRear =
        nominalLoads[1] / (kGravity * coupledMemory.slip[1] * (after[1] / before[1]));
    const auto& recoupled = sync.publications[sync.phaseFirst[3]];
    check(coupledMemory.valid && recoupled.restarted &&
              relative(recoupled.stiffness.tractorRear, expectedRear) < 1.0e-12 &&
              relative(recoupled.stiffness.semitrailer, coupledPrior.semitrailer) < 1.0e-12,
          "recoupling: memory carried (S40a), C2r from the prior", recoupled.stiffness.tractorRear,
          expectedRear);

    std::printf("the same with every window solve on a worker thread, handed back at once\n");
    const auto immediate = runScenario(
        truth, phases, config,
        [](csi::OnlineStiffnessIdentifier& identifier, double now) {
            if (const auto job = identifier.takeJob(now)) {
                identifier.handBack(runOnThread(*job));
            }
            return identifier.publish(now);
        },
        [](auto&) {});
    bool identical = immediate.publications.size() == sync.publications.size();
    for (std::size_t k = 0; k < sync.publications.size() && identical; ++k) {
        identical = sameUpdate(immediate.publications[k], sync.publications[k]);
    }
    const auto& a = immediate.ends.back();
    const auto& s = sync.ends.back();
    check(identical && a.windowSolves == s.windowSolves && a.windowAccepted == s.windowAccepted &&
              a.discardedWindows == 0 && a.slipLevelVariance == s.slipLevelVariance,
          "asynchronous publications bitwise identical",
          static_cast<double>(immediate.publications.size()),
          static_cast<double>(sync.publications.size()));

    std::printf("window solves handed back 1 s late, while the control cycle goes on\n");
    struct Flight {
        csi::OnlineWindowJob job;
        csi::OnlineWindowOutcome outcome;
        std::thread worker;
        std::size_t due{};
    };
    std::deque<std::unique_ptr<Flight>> flights;
    std::size_t cycles = 0;
    const auto handBackDue = [&](csi::OnlineStiffnessIdentifier& identifier, std::size_t now) {
        while (!flights.empty() && flights.front()->due <= now) {
            flights.front()->worker.join();
            identifier.handBack(flights.front()->outcome);
            flights.pop_front();
        }
    };
    const auto late = runScenario(
        truth, phases, config,
        [&](csi::OnlineStiffnessIdentifier& identifier, double now) {
            ++cycles;
            handBackDue(identifier, cycles);
            if (auto job = identifier.takeJob(now)) {
                auto flight = std::make_unique<Flight>();
                flight->job = std::move(*job);
                flight->due = cycles + 20;
                Flight* raw = flight.get();
                flight->worker = std::thread(
                    [raw] { raw->outcome = csi::OnlineStiffnessIdentifier::runJob(raw->job); });
                flights.push_back(std::move(flight));
            }
            return identifier.publish(now);
        },
        [&](csi::OnlineStiffnessIdentifier& identifier) {
            handBackDue(identifier, std::numeric_limits<std::size_t>::max());
        });
    std::size_t lateWindows = 0;
    for (const auto& update : late.publications) {
        lateWindows += update.windowUsed ? 1 : 0;
    }
    const auto& l = late.ends.back();
    double lateWorst = 0.0;
    for (std::size_t p = 0; p < phases.size(); ++p) {
        lateWorst = std::max(lateWorst, worstOf(axleErrors(late.ends[p].stiffness, phases[p])));
    }
    check(l.windowSolves == s.windowSolves && l.windowAccepted >= 4 && lateWindows >= 4 &&
              l.discardedWindows < l.windowSolves / 4,
          "late outcomes are used by the next evaluation", static_cast<double>(l.windowAccepted),
          static_cast<double>(s.windowAccepted));
    check(lateWorst < 0.06, "late outcomes: worst axle error at the phase ends", lateWorst, 0.06);
    const double meanSolve =
        a.windowComputeSeconds / static_cast<double>(std::max<std::size_t>(a.windowSolves, 1));
    std::printf("  %zu publications; windows %zu / %zu (late %zu / %zu, %zu discarded); "
                "mean solve %.1f ms\n",
                sync.publications.size(), s.windowAccepted, s.windowSolves, l.windowAccepted,
                l.windowSolves, l.discardedWindows, 1.0e3 * meanSolve);

    std::printf("memory export and import\n");
    const auto coupled = csi::VehicleConfiguration::semitrailer;
    const auto stored = sync.atEnd;
    csi::OnlineStiffnessIdentifier restarted(truth.vehicle, coupled, config, stored);
    csi::OnlineStiffnessIdentifier imported(truth.vehicle, coupled, config);
    const auto priorStart = imported.poll(0.0);
    imported.importMemory(stored);
    const auto& entry = stored.semitrailer;
    const auto storedBefore = csi::priorSlipPerLateralAcceleration(entry.loads, config.prior);
    const auto storedAfter = csi::priorSlipPerLateralAcceleration(nominalLoads, config.prior);
    const double carriedRear =
        nominalLoads[1] / (kGravity * entry.slip[1] * (storedAfter[1] / storedBefore[1]));
    const auto r0 = restarted.poll(0.0);
    const auto i0 = imported.poll(0.0);
    check(stored.tractorOnly.valid && entry.valid && r0 && i0 && r0->restarted &&
              relative(r0->stiffness.tractorRear, carriedRear) < 1.0e-12 &&
              restarted.memory().tractorOnly.slip == stored.tractorOnly.slip &&
              restarted.memory().tractorOnly.variance == stored.tractorOnly.variance,
          "power cycle: restart carried to the nominal loads (S40a)",
          r0 ? r0->stiffness.tractorRear : 0.0, carriedRear);
    // The same drive into both: importMemory() equals the constructor.
    std::vector<csi::OnlineIdentifierUpdate> fromConstructor;
    std::vector<csi::OnlineIdentifierUpdate> fromImport;
    feed(restarted, phases[3], 0.0, truth.vehicle.m1, [&](double now) {
        if (const auto update = restarted.poll(now)) {
            fromConstructor.push_back(*update);
        }
    }, [&] { return restarted.status().lastEvaluationTime > 150.0; });
    feed(imported, phases[3], 0.0, truth.vehicle.m1, [&](double now) {
        if (const auto update = imported.poll(now)) {
            fromImport.push_back(*update);
        }
    }, [&] { return imported.status().lastEvaluationTime > 150.0; });
    bool equal = priorStart && priorStart->restarted && r0 && i0 && sameUpdate(*r0, *i0) &&
                 fromConstructor.size() == fromImport.size() && fromConstructor.size() >= 3;
    for (std::size_t k = 0; k < fromConstructor.size() && equal; ++k) {
        equal = sameUpdate(fromConstructor[k], fromImport[k]);
    }
    check(equal && imported.status().generation == restarted.status().generation + 1,
          "importMemory() continues exactly like the constructor",
          static_cast<double>(fromImport.size()), static_cast<double>(fromConstructor.size()));
}

// Feeds `phase`, evaluating every cycle but handing nothing back, until a
// window job is taken.
std::optional<csi::OnlineWindowJob> firstJob(csi::OnlineStiffnessIdentifier& identifier,
                                             const Phase& phase, double tractorMass) {
    std::optional<csi::OnlineWindowJob> job;
    feed(
        identifier, phase, 0.0, tractorMass,
        [&](double now) {
            job = identifier.takeJob(now);
            (void)identifier.publish(now);
        },
        [&] { return job.has_value(); });
    return job;
}

void testStaleOutcomes(const Truth& truth, const std::vector<Phase>& phases,
                       const csi::OnlineIdentifierConfig& config) {
    std::printf("stale window outcomes are discarded\n");
    const auto coupled = csi::VehicleConfiguration::semitrailer;
    const double m1 = truth.vehicle.m1;
    {
        csi::OnlineStiffnessIdentifier identifier(truth.vehicle, coupled, config);
        const auto job = firstJob(identifier, phases[1], m1);
        bool passed = job.has_value();
        if (passed) {
            identifier.setConfiguration(csi::VehicleConfiguration::tractorOnly);
            identifier.handBack(runOnThread(*job));
            const auto update = identifier.publish(job->time + 1.0);
            passed = identifier.status().discardedWindows == 1 && update && update->restarted &&
                     !update->windowUsed && identifier.status().windowAccepted == 0;
        }
        check(passed, "outcome from before a coupling change",
              static_cast<double>(identifier.status().discardedWindows), 1.0);
    }
    {
        csi::OnlineStiffnessIdentifier identifier(truth.vehicle, coupled, config);
        const auto job = firstJob(identifier, phases[1], m1);
        bool passed = job.has_value();
        if (passed) {
            const auto generation = identifier.status().generation;
            identifier.setTotalMass(m1 + 1.5 * truth.vehicle.m2);
            const bool applied = identifier.status().generation == generation + 1;
            identifier.handBack(runOnThread(*job));
            passed = applied && identifier.status().discardedWindows == 1;
        }
        check(passed, "outcome from before an applied mass estimate",
              static_cast<double>(identifier.status().discardedWindows), 1.0);
    }
    {
        csi::OnlineStiffnessIdentifier identifier(truth.vehicle, coupled, config);
        const auto job = firstJob(identifier, phases[1], m1);
        bool passed = job.has_value();
        if (passed) {
            identifier.handBack(runOnThread(*job));
            identifier.importMemory(identifier.memory());
            const auto update = identifier.publish(job->time + 1.0);
            passed = identifier.status().discardedWindows == 1 && update && update->restarted &&
                     !update->windowUsed;
        }
        check(passed, "waiting outcome dropped by a memory import",
              static_cast<double>(identifier.status().discardedWindows), 1.0);
    }
    {
        // Two jobs taken in turn without an evaluation, handed back newest first.
        const auto alone = csi::VehicleConfiguration::tractorOnly;
        csi::OnlineStiffnessIdentifier identifier(truth.vehicle, alone, config);
        std::vector<csi::OnlineWindowJob> jobs;
        feed(
            identifier, phases[0], 0.0, m1,
            [&](double now) {
                if (auto job = identifier.takeJob(now)) {
                    jobs.push_back(std::move(*job));
                }
            },
            [&] { return jobs.size() == 2; });
        bool reversed = jobs.size() == 2;
        if (reversed) {
            identifier.handBack(runOnThread(jobs[1]));
            identifier.handBack(runOnThread(jobs[0]));
            reversed = identifier.status().discardedWindows == 1;
        }
        check(reversed, "outcome older than one handed back",
              static_cast<double>(identifier.status().discardedWindows), 1.0);
    }
}

void testInvalidInput(const Truth& truth, const std::vector<Phase>& phases,
                      const csi::OnlineIdentifierConfig& config) {
    std::printf("invalid input is rejected and counted, not thrown\n");
    const auto alone = csi::VehicleConfiguration::tractorOnly;
    const auto coupled = csi::VehicleConfiguration::semitrailer;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    bool threw = false;
    try {
        csi::OnlineStiffnessIdentifier identifier(truth.vehicle, coupled, config);
        (void)identifier.poll(0.0);
        identifier.addSample({1.0, 0.0, 0.0, 0.0, 15.0});
        identifier.addSample({1.05, nan, 0.0, 0.0, 15.0});
        identifier.addSample({0.5, 0.0, 0.0, 0.0, 15.0});
        identifier.addSample({1.0, 0.0, 0.0, 0.0, 15.0});
        identifier.addSample({inf, 0.0, 0.0, 0.0, 15.0});
        identifier.addSample({1.05, 0.0, 0.0, 0.0, 0.0});  // standstill: accepted
        identifier.addLidar({nan, 0.0});
        identifier.addLidar({1.0, inf});
        identifier.addLidar({1.0, 0.0});
        identifier.setTotalMass(nan);
        identifier.setTotalMass(0.0);
        identifier.setTotalMass(-5.0);
        const auto rejectedTime = identifier.poll(nan);
        const auto& s = identifier.status();
        check(s.rejectedSamples == 4, "non-finite, earlier or repeated samples rejected",
              static_cast<double>(s.rejectedSamples), 4.0);
        check(s.rejectedPackets == 2, "non-finite lidar packets rejected",
              static_cast<double>(s.rejectedPackets), 2.0);
        check(s.rejectedMasses == 3 && s.payloadChanges == 0,
              "non-finite or non-positive masses rejected", static_cast<double>(s.rejectedMasses),
              3.0);
        check(!rejectedTime && s.rejectedEvaluations == 1, "non-finite evaluation time rejected",
              static_cast<double>(s.rejectedEvaluations), 1.0);
        csi::OnlineStiffnessIdentifier tractor(truth.vehicle, alone, config);
        tractor.setTotalMass(40000.0);
        check(tractor.status().rejectedMasses == 0 && tractor.status().payloadChanges == 0 &&
                  tractor.vehicle().m2 == 0.0,
              "a mass estimate alone is ignored", 0.0, 0.0);

        auto badConfig = config;
        badConfig.scoring.initialDamping = 0.0;
        csi::OnlineStiffnessIdentifier invalid(truth.vehicle, alone, badConfig);
        invalid.addSample({1.0, nan, 0.0, 0.0, 15.0});
        invalid.setTotalMass(nan);
        check(invalid.validationError().find("initialDamping") != std::string::npos &&
                  !invalid.poll(0.0) && !invalid.takeJob(0.0) &&
                  invalid.status().rejectedSamples == 0 && !invalid.memory().tractorOnly.valid,
              "invalid configuration reported, nothing published", 0.0, 0.0);
        auto noSemitrailer = truth.vehicle;
        noSemitrailer.m2 = nan;
        const csi::OnlineStiffnessIdentifier unusable(noSemitrailer, alone, config);
        check(unusable.validationError().find("m2") != std::string::npos,
              "both configurations must be representable", 0.0, 0.0);
        auto badPrior = config;
        badPrior.prior.semitrailer.tyres = 0;
        const csi::OnlineStiffnessIdentifier noPrior(truth.vehicle, alone, badPrior);
        check(noPrior.validationError().find("tyres") != std::string::npos,
              "invalid tyre data reported", 0.0, 0.0);

        // Memory entries: one corrupt, one with a negative variance.
        csi::OnlineIdentifierMemory corrupt;
        corrupt.tractorOnly = {
            true, {49050.0, 29430.0, 0.0}, {0.02, nan, 0.0}, {1.0e-6, 1.0e-6, 0.0}};
        corrupt.semitrailer = {true, {50000.0, 100000.0, 100000.0}, {0.02, 0.02, 0.02},
                               {1.0e-6, -1.0e-6, 1.0e-6}};
        csi::OnlineStiffnessIdentifier fresh(truth.vehicle, alone, config, corrupt);
        const auto start = fresh.poll(0.0);
        const auto prior = csi::buildTractorOnlyPrior(truth.vehicle, config.prior);
        fresh.importMemory(corrupt);
        check(fresh.status().rejectedMemoryEntries == 4 && start &&
                  relative(start->stiffness.tractorRear, prior.stiffness.tractorRear) < 1.0e-12 &&
                  !fresh.memory().semitrailer.valid,
              "unusable memory entries ignored and counted",
              static_cast<double>(fresh.status().rejectedMemoryEntries), 4.0);

        // Window data the filter cannot use: a standstill sample, a scoring
        // scale of the wrong size.
        csi::OnlineStiffnessIdentifier source(truth.vehicle, coupled, config);
        auto job = firstJob(source, phases[1], truth.vehicle.m1);
        bool rejected = job.has_value();
        if (rejected) {
            auto standstill = *job;
            standstill.samples[standstill.samples.size() / 2].speed = 0.0;
            auto wrongScale = *job;
            wrongScale.scoring.scale = {1.0, 1.0};
            auto empty = *job;
            empty.samples.resize(1);
            const auto a = csi::OnlineStiffnessIdentifier::runJob(standstill);
            const auto b = csi::OnlineStiffnessIdentifier::runJob(wrongScale);
            const auto c = csi::OnlineStiffnessIdentifier::runJob(empty);
            rejected = !a.solved && !a.accepted && !b.solved && !b.accepted && !c.solved &&
                       !c.accepted && a.coordinates == job->start;
        }
        check(rejected, "unusable window data: not solved, not accepted", 0.0, 0.0);
    } catch (...) {
        threw = true;
    }
    check(!threw, "no exception escaped", threw ? 1.0 : 0.0, 0.0);
}

}  // namespace

int main(int argc, char** argv) {
    const Truth truth;
    Noise noise(argc > 1 ? std::stoull(argv[1]) : 2031);
    const std::array<double, 4> masses{0.0, 18000.0, 0.0, 26000.0};
    const std::array<std::size_t, 4> blocks{12, 12, 8, 12};
    std::vector<Phase> phases(masses.size());
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const bool coupled = masses[p] > 0.0;
        phases[p].configuration = coupled ? csi::VehicleConfiguration::semitrailer
                                          : csi::VehicleConfiguration::tractorOnly;
        phases[p].semitrailerMass = masses[p];
        phases[p].truth = trueStiffness(truth, masses[p]);
        const auto vehicle = coupled ? withPayload(truth.vehicle, masses[p]) : truth.vehicle;
        phases[p].drive = simulate(truth, vehicle, phases[p].truth, coupled,
                                   phaseProfile(blocks[p], noise), noise);
    }
    const auto config = testConfig(truth);
    testInvalidInput(truth, phases, config);
    testScenario(truth, phases, config);
    testStaleOutcomes(truth, phases, config);
    if (failures == 0) {
        std::printf("All online identifier checks passed.\n");
    } else {
        std::printf("%d online identifier checks FAILED.\n", failures);
    }
    return failures == 0 ? 0 : 1;
}
