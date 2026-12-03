// Self-contained test of online_hybrid_identifier.hpp (C++17 standard library
// only, docs/5 section 9.11). One tractor drives alone, coupled with a
// semitrailer under a total-mass estimate, and alone again on a flat road,
// then alone on a banked road; (S37b) and (K27) are integrated by RK4 and
// sampled like the real sensors (offsets, noise, an accelerometer scale, the
// bank in the specific force, lidar delays of 100-400 ms known by arrival
// only), as in the self-tests of the members:
//  1. on the flat road the identifier publishes until the first batch that
//     passes the gates, then the PSO identifier; thin coupled batches are
//     gated and leave the identifier in charge;
//  2. a configuration change restarts on the identifier, which kept running
//     and remembers;
//  3. on the banked road every batch is gated and the identifier stays;
//  4. the asynchronous path reproduces poll() bit for bit;
//  5. memory export and import; invalid input is rejected, nothing is thrown.
// Exit code 0 when every check passes.
#include "online_hybrid_identifier.hpp"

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
    std::printf("  %-56s %s  (%.6g, reference %.6g)\n", what, passed ? "ok  " : "FAIL", value,
                reference);
    failures += passed ? 0 : 1;
}

double relative(double value, double reference) { return std::abs(value / reference - 1.0); }

bool same(const csi::Stiffness& a, const csi::Stiffness& b) {
    return a.tractorFront == b.tractorFront && a.tractorRear == b.tractorRear &&
           a.semitrailer == b.semitrailer;
}

bool sameUpdate(const csi::HybridUpdate& a, const csi::HybridUpdate& b) {
    return a.time == b.time && a.configuration == b.configuration && same(a.stiffness, b.stiffness) &&
           a.source == b.source && a.handover == b.handover;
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

// ---- Truth: (S37b) alone, (K27) coupled, with a road bank --------------------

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

// Four states either way; alone r2 and phi stay zero.
csi::LinearModel truthModel(const Truth& truth, bool coupled, double speed) {
    csi::LinearModel m;
    if (coupled) {
        m = csi::CorneringStiffnessIdentifier::model(truth.vehicle, truth.coupled, speed);
    } else {
        const auto t = csi::CorneringStiffnessIdentifier::tractorModel(truth.vehicle, truth.alone,
                                                                       speed);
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
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            const auto stage = std::min(static_cast<std::size_t>(t / 5.0), levels.size() - 1);
            const double level = stage == 0 ? 0.0 : levels[stage - 1];
            out[i] = level + (levels[stage] - level) *
                                 blend((t - 5.0 * static_cast<double>(stage)) / 2.0);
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
    std::vector<csi::Sample> samples;     // 20 Hz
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
    Drive drive;
    double totalMass{};  // > 0: estimates once per second from 30 s on [kg]
};

// 10 % high when it arrives, settling on the true mass.
double totalMassEstimate(double totalMass, double t) {
    return totalMass * (1.0 + 0.10 * std::exp(-(t - 30.0) / 40.0));
}

double phaseStart(const std::vector<Phase>& phases, std::size_t index) {
    double offset = 0.0;
    for (std::size_t p = 0; p < index; ++p) {
        offset += phases[p].drive.samples.back().time + 60.0;
    }
    return offset;
}

// Feeds one phase on the identifier clock shifted by `offset`; cycle(time)
// after every sample.
template <class Cycle>
void feed(csi::HybridOnlineIdentifier& hybrid, const Phase& phase, double offset,
          const Cycle& cycle) {
    std::size_t next = 0;
    double nextMass = 30.0;
    for (const auto& raw : phase.drive.samples) {
        auto sample = raw;
        sample.time += offset;
        hybrid.addSample(sample);
        while (next < phase.drive.lidar.size() && phase.drive.lidar[next].arrivalTime <= raw.time) {
            auto packet = phase.drive.lidar[next++];
            packet.arrivalTime += offset;
            hybrid.addLidar(packet);
        }
        if (phase.totalMass > 0.0 && raw.time >= nextMass) {
            hybrid.setTotalMass(totalMassEstimate(phase.totalMass, raw.time));
            nextMass += 1.0;
        }
        cycle(sample.time);
    }
}

struct PhaseTrace {
    std::size_t first{};        // index of the phase's first publication
    std::size_t count{};        // publications in the phase
    double firstBatch{std::numeric_limits<double>::quiet_NaN()};  // first published batch [s]
    std::size_t gatedBefore{};  // batches of the phase gated before it
    csi::Stiffness batchResult{};  // of the first published batch
    std::size_t identifierWindows{};  // window solves while the PSO was in charge
    csi::HybridStatus end{};
};

struct Trace {
    std::vector<csi::HybridUpdate> publications;
    std::vector<PhaseTrace> phases;
    csi::OnlineIdentifierMemory memory;  // at the end
    csi::PeriodicPsoStatus pso;          // at the end
};

// cycle(hybrid, time) returns the publication of one control cycle.
template <class Cycle>
Trace runScenario(const Truth& truth, const std::vector<Phase>& phases,
                  const csi::HybridConfig& config, const Cycle& cycle) {
    csi::HybridOnlineIdentifier hybrid(truth.vehicle, phases.front().configuration, config);
    Trace trace;
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const double offset = phaseStart(phases, p);
        hybrid.setConfiguration(phases[p].configuration);
        PhaseTrace phase;
        phase.first = trace.publications.size();
        const std::size_t batches = hybrid.pso().status().batches;
        const std::size_t gated = hybrid.pso().status().gatedBatches;
        feed(hybrid, phases[p], offset, [&](double now) {
            const auto before = hybrid.identifier().status().windowSolves;
            const auto update = cycle(hybrid, now);
            if (update) {
                trace.publications.push_back(*update);
            }
            const auto& pso = hybrid.pso().status();
            if (std::isnan(phase.firstBatch) && pso.batches > batches) {
                phase.firstBatch = now;
                phase.gatedBefore = pso.gatedBatches - gated;
                phase.batchResult = pso.stiffness;
            }
            if (hybrid.status().source == csi::HybridSource::pso) {
                phase.identifierWindows += hybrid.identifier().status().windowSolves - before;
            }
        });
        phase.count = trace.publications.size() - phase.first;
        phase.end = hybrid.status();
        trace.phases.push_back(phase);
    }
    trace.memory = hybrid.memory();
    trace.pso = hybrid.pso().status();
    return trace;
}

csi::HybridConfig testConfig(const Truth& truth) {
    csi::HybridConfig config;
    config.pso.yawRateReference = truth.yawRateBias;  // a standstill calibration
    config.pso.segmentLength = 40.0;
    config.pso.batchPeriod = 100.0;
    config.pso.maximumSegments = 10;
    config.pso.direct.particles = 12;
    config.pso.direct.swarmIterations = 40;
    config.pso.direct.stallIterations = 10;
    config.pso.direct.refinementIterations = 6;
    config.identifier.gradient.yawRateBias = truth.yawRateBias;
    config.identifier.prediction.initialOffsets[1] = truth.yawRateBias;
    config.identifier.prediction.yawRateBiasStd = 0.02 * kDeg;
    return config;
}

std::optional<csi::HybridUpdate> pollCycle(csi::HybridOnlineIdentifier& hybrid, double now) {
    return hybrid.poll(now);
}

// Each job on a worker thread, handed back within the cycle.
std::optional<csi::HybridUpdate> asynchronousCycle(csi::HybridOnlineIdentifier& hybrid,
                                                   double now) {
    if (const auto batch = hybrid.takeBatchJob()) {
        csi::PeriodicPsoOutcome outcome;
        std::thread worker(
            [&outcome, &batch] { outcome = csi::HybridOnlineIdentifier::runBatchJob(*batch); });
        worker.join();
        hybrid.handBackBatch(outcome);
    }
    if (const auto window = hybrid.takeWindowJob(now)) {
        csi::OnlineWindowOutcome outcome;
        std::thread worker(
            [&outcome, &window] { outcome = csi::HybridOnlineIdentifier::runWindowJob(*window); });
        worker.join();
        hybrid.handBackWindow(outcome);
    }
    return hybrid.publish(now);
}

// ---- Checks ------------------------------------------------------------------

// Every publication of the phase from the identifier until the first published
// batch, the PSO identifier from then on.
bool handsOverOnce(const Trace& trace, std::size_t p) {
    const auto& phase = trace.phases[p];
    bool ordered = phase.count > 0;
    bool pso = false;
    std::size_t handovers = 0;
    for (std::size_t i = phase.first; i < phase.first + phase.count && ordered; ++i) {
        const auto& u = trace.publications[i];
        handovers += u.handover ? 1 : 0;
        pso = pso || u.handover;
        ordered = (u.source == csi::HybridSource::pso) == pso &&
                  (!u.handover || (u.time == phase.firstBatch && same(u.stiffness, phase.batchResult)));
    }
    return ordered && handovers == 1 && phase.end.handoverTime == phase.firstBatch;
}

void testFlatScenario(const Truth& truth, const std::vector<Phase>& phases,
                      const csi::HybridConfig& config) {
    std::printf("flat road: alone, coupled with a total-mass estimate, alone\n");
    const auto sync = runScenario(truth, phases, config, pollCycle);
    const auto& first = sync.publications.front();
    const auto prior = csi::buildTractorOnlyPrior(truth.vehicle, config.identifier.prior).stiffness;
    check(first.source == csi::HybridSource::identifier && !first.handover &&
              relative(first.stiffness.tractorRear, prior.tractorRear) < 1.0e-12,
          "starts with the identifier at the prior", first.stiffness.tractorRear, prior.tractorRear);
    const auto& alone = sync.phases[0];
    check(handsOverOnce(sync, 0) && alone.end.source == csi::HybridSource::pso,
          "alone: identifier, then PSO from the first batch", alone.firstBatch,
          alone.end.handoverTime);
    check(alone.firstBatch > 0.0 && alone.identifierWindows >= 1,
          "the identifier keeps running under the PSO", static_cast<double>(alone.identifierWindows),
          1.0);
    const auto& coupled = sync.phases[1];
    const auto& start = sync.publications[coupled.first];
    const auto coupledPrior =
        csi::buildStiffnessPrior(truth.vehicle, config.identifier.prior).stiffness;
    check(start.source == csi::HybridSource::identifier && !start.handover &&
              start.configuration == csi::VehicleConfiguration::semitrailer &&
              relative(start.stiffness.semitrailer, coupledPrior.semitrailer) < 1.0e-12,
          "coupling restarts on the identifier", start.stiffness.semitrailer,
          coupledPrior.semitrailer);
    check(handsOverOnce(sync, 1) && coupled.gatedBefore >= 1,
          "coupled: thin batches gated, PSO from the first passing",
          static_cast<double>(coupled.gatedBefore), 1.0);
    check(relative(coupled.batchResult.semitrailer, truth.coupled.semitrailer) < 0.08 &&
              relative(coupled.batchResult.tractorRear, truth.coupled.tractorRear) < 0.08,
          "coupled: the PSO result within 8 %", coupled.batchResult.semitrailer,
          truth.coupled.semitrailer);
    const auto& again = sync.phases[2];
    const auto& restart = sync.publications[again.first];
    check(restart.source == csi::HybridSource::identifier && handsOverOnce(sync, 2) &&
              relative(again.batchResult.tractorRear, truth.alone.tractorRear) < 0.03,
          "alone again: identifier restart, then PSO", again.firstBatch, again.end.handoverTime);
    check(sync.memory.tractorOnly.valid && sync.memory.semitrailer.valid,
          "the identifier remembers both configurations", 1.0, 1.0);
    std::printf("  %zu publications; PSO from %.0f / %.0f / %.0f s after %zu / %zu / %zu gated "
                "batches\n",
                sync.publications.size(), alone.firstBatch - phaseStart(phases, 0),
                coupled.firstBatch - phaseStart(phases, 1), again.firstBatch - phaseStart(phases, 2),
                alone.gatedBefore, coupled.gatedBefore, again.gatedBefore);

    std::printf("the same with both jobs on worker threads\n");
    const auto async = runScenario(truth, phases, config, asynchronousCycle);
    bool identical = async.publications.size() == sync.publications.size();
    for (std::size_t i = 0; i < sync.publications.size() && identical; ++i) {
        identical = sameUpdate(async.publications[i], sync.publications[i]);
    }
    check(identical, "asynchronous publications bitwise identical",
          static_cast<double>(async.publications.size()), static_cast<double>(sync.publications.size()));

    std::printf("memory export and import\n");
    const auto alonePhase = csi::VehicleConfiguration::tractorOnly;
    csi::HybridOnlineIdentifier fresh(truth.vehicle, alonePhase, config);
    csi::HybridOnlineIdentifier restarted(truth.vehicle, alonePhase, config, sync.memory);
    csi::HybridOnlineIdentifier imported(truth.vehicle, alonePhase, config);
    imported.importMemory(sync.memory);
    csi::OnlineStiffnessIdentifier reference(truth.vehicle, alonePhase, config.identifier,
                                             sync.memory);
    const auto a = restarted.poll(0.0);
    const auto b = imported.poll(0.0);
    const auto c = reference.poll(0.0);
    const auto d = fresh.poll(0.0);
    check(a && b && c && d && same(a->stiffness, c->stiffness) && same(b->stiffness, c->stiffness) &&
              a->source == csi::HybridSource::identifier && !same(a->stiffness, d->stiffness) &&
              restarted.memory().semitrailer.valid,
          "a stored memory restarts the identifier", a ? a->stiffness.tractorRear : 0.0,
          c ? c->stiffness.tractorRear : 0.0);
}

void testBankedRoad(const Truth& truth, const Phase& banked, const csi::HybridConfig& config) {
    std::printf("banked road alone: the PSO batches are gated, the identifier stays\n");
    const auto trace = runScenario(truth, {banked}, config, pollCycle);
    bool identifier = !trace.publications.empty();
    for (const auto& u : trace.publications) {
        identifier = identifier && u.source == csi::HybridSource::identifier && !u.handover;
    }
    const auto& phase = trace.phases[0];
    check(identifier && phase.end.source == csi::HybridSource::identifier &&
              std::isnan(phase.end.handoverTime) && std::isnan(phase.firstBatch),
          "every publication from the identifier", static_cast<double>(trace.publications.size()),
          0.0);
    const auto& pso = trace.pso;
    check(pso.gatedBatches >= 1 && pso.batches == 0 &&
              pso.lastResult.normalizedResidual[2] > config.pso.maximumAccelerometerResidual,
          "PSO batches gated by the accelerometer residual", pso.lastResult.normalizedResidual[2],
          config.pso.maximumAccelerometerResidual);
}

void testInvalidInput(const Truth& truth, const csi::HybridConfig& config) {
    std::printf("invalid input is rejected and counted, not thrown\n");
    const auto alone = csi::VehicleConfiguration::tractorOnly;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    bool threw = false;
    try {
        csi::HybridOnlineIdentifier hybrid(truth.vehicle, alone, config);
        (void)hybrid.poll(0.0);
        hybrid.addSample({1.0, 0.0, 0.0, 0.0, 15.0});
        hybrid.addSample({1.05, nan, 0.0, 0.0, 15.0});
        hybrid.addSample({0.5, 0.0, 0.0, 0.0, 15.0});
        hybrid.addLidar({nan, 0.0});
        hybrid.setTotalMass(-1.0);
        check(hybrid.pso().status().rejectedSamples == 2 &&
                  hybrid.identifier().status().rejectedSamples == 2 &&
                  hybrid.pso().status().rejectedPackets == 1 &&
                  hybrid.identifier().status().rejectedPackets == 1 &&
                  hybrid.pso().status().rejectedMasses == 1 &&
                  hybrid.identifier().status().rejectedMasses == 1 && !hybrid.poll(1.1),
              "both members reject and count", static_cast<double>(hybrid.pso().status().rejectedSamples),
              2.0);
        auto mismatch = config;
        mismatch.identifier.loadChangeThreshold = 0.1;
        csi::HybridOnlineIdentifier inconsistent(truth.vehicle, alone, mismatch);
        inconsistent.addSample({1.0, 0.0, 0.0, 0.0, 15.0});
        check(inconsistent.validationError().find("same semitrailer mass") != std::string::npos &&
                  !mismatch.validationError().empty() && !inconsistent.poll(0.0) &&
                  !inconsistent.takeBatchJob() && !inconsistent.takeWindowJob(0.0) &&
                  inconsistent.pso().status().rejectedSamples == 0,
              "members with different mass rules: invalid", 0.0, 0.0);
        auto badMember = config;
        badMember.pso.minimumSegments = 0;
        badMember.identifier.publishPeriod = -1.0;
        const csi::HybridOnlineIdentifier invalid(truth.vehicle, alone, badMember);
        check(invalid.validationError().find("pso: ") != std::string::npos &&
                  invalid.validationError().find("identifier: ") != std::string::npos,
              "member errors reported with their source", 0.0, 0.0);
        csi::Vehicle noTractor = truth.vehicle;
        noTractor.m1 = 0.0;
        const csi::HybridOnlineIdentifier unusable(noTractor, alone, config);
        check(unusable.validationError().find("m1") != std::string::npos &&
                  config.validationError().empty(),
              "invalid vehicle reported", 0.0, 0.0);
    } catch (...) {
        threw = true;
    }
    check(!threw, "no exception escaped", threw ? 1.0 : 0.0, 0.0);
}

}  // namespace

int main() {
    const Truth truth;
    Noise noise(2029);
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
    banked.drive = simulate(truth, false, phaseProfile(8, true, noise), noise);
    const auto config = testConfig(truth);
    testInvalidInput(truth, config);
    testFlatScenario(truth, phases, config);
    testBankedRoad(truth, banked, config);
    if (failures == 0) {
        std::printf("All hybrid identifier checks passed.\n");
    } else {
        std::printf("%d hybrid identifier checks FAILED.\n", failures);
    }
    return failures == 0 ? 0 : 1;
}
