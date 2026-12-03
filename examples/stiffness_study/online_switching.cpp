#include "online_switching.hpp"

#include "campaign.hpp"
#include "manoeuvres.hpp"
#include "truth_vehicle.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <thread>
#include <utility>

namespace stiffness_study {
namespace {

constexpr double kToDeg = 57.29577951308232;

double percent(double value, double reference) {
    return 100.0 * (value / reference - 1.0);
}

double secondsSince(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

struct PhaseData {
    std::unique_ptr<TruthVehicle> truth;
    truck_model::CorneringStiffness stiffness{};
    truck_model::Parameters equivalent{};
    SimulatedRun drive;
    Dataset validation;
};

PhaseData simulatePhase(const SwitchingPhase& phase, const SensorConfig& production,
                        bool flatRoad) {
    const bool coupled = phase.semitrailerMass > 0.0;
    const auto geometry = studyGeometry(coupled ? phase.semitrailerMass : 18000.0);
    PhaseData data;
    data.truth = std::make_unique<TruthVehicle>(coupled ? defaultTruthVehicle(geometry)
                                                        : defaultTruthTractor(geometry));
    data.stiffness = data.truth->linearizedStiffness();
    data.equivalent = data.truth->equivalentParameters(15.0);
    auto sensors = production;
    sensors.seed = phase.seed;
    auto profile = highwayDrive(*data.truth, phase.duration, phase.seed + 7);
    if (flatRoad) {
        std::fill(profile.bank.begin(), profile.bank.end(), 0.0);
    }
    data.drive = simulateRun(*data.truth, profile, sensors);
    SensorConfig validationSensors;
    validationSensors.samplePeriod = 0.02;
    validationSensors.seed = 5000 + phase.seed;
    data.validation = validationCampaign(*data.truth, validationSensors, false);
    return data;
}

std::vector<PhaseData> simulatePhases(const std::vector<SwitchingPhase>& phases,
                                      const SensorConfig& production, bool flatRoad) {
    std::vector<PhaseData> data(phases.size());
    std::vector<std::thread> pool;
    for (std::size_t p = 0; p < phases.size(); ++p) {
        pool.emplace_back([&, p] { data[p] = simulatePhase(phases[p], production, flatRoad); });
    }
    for (auto& thread : pool) {
        thread.join();
    }
    return data;
}

SwitchingPoint point(const PhaseData& data, const truck_model::Parameters& estimate, bool coupled) {
    SwitchingPoint p;
    p.error = {percent(estimate.c1f, data.stiffness.tractorFront),
               percent(estimate.c1r, data.stiffness.tractorRear),
               coupled ? percent(estimate.c2r, data.stiffness.semitrailer)
                       : std::numeric_limits<double>::quiet_NaN()};
    const auto e = predictionErrors(data.validation.runs, estimate, 2.0, 0.5);
    p.lateral = e.lateral.back();
    p.articulation = e.articulation.back() * kToDeg;
    return p;
}

// The batch that has just run to a result, published or gated; its search
// box is minimumCoefficient to maximumCoefficient times the axle loads of the
// nominal vehicle with the applied semitrailer mass. `published` is the
// scheme's current vehicle, whose stiffness the batch result replaces.
SwitchingBatch batchOf(const truck_model::PeriodicDirectStatus& status,
                       const truck_model::Parameters& nominal,
                       const truck_model::Parameters& published, bool coupled, double time,
                       bool passed, const PhaseData& data) {
    const auto& result = status.lastResult;
    auto vehicle = nominal;
    if (coupled) {
        vehicle.m2 = status.semitrailerMass;
    }
    const auto loads = coupled ? truck_model::staticAxleLoads(vehicle)
                               : truck_model::tractorOnlyAxleLoads(vehicle);
    SwitchingBatch batch;
    batch.time = time;
    batch.segments = result.segments.size();
    batch.normalizedResidual = result.normalizedResidual;
    batch.relativeStd = result.relativeStd;
    batch.accelerometerScale = result.accelerometerScale;
    batch.accelerometerBias = result.accelerometerBias;
    batch.coefficient = {result.stiffness.tractorFront / loads.tractorFront,
                         result.stiffness.tractorRear / loads.tractorRear,
                         coupled ? result.stiffness.semitrailer / loads.semitrailer
                                 : std::numeric_limits<double>::quiet_NaN()};
    batch.passed = passed;
    auto estimate = published;
    estimate.c1f = result.stiffness.tractorFront;
    estimate.c1r = result.stiffness.tractorRear;
    estimate.c2r = coupled ? result.stiffness.semitrailer : 0.0;
    batch.result = point(data, estimate, coupled);
    return batch;
}

truck_model::VehicleConfiguration configurationOf(const SwitchingPhase& phase) {
    return phase.semitrailerMass > 0.0 ? truck_model::VehicleConfiguration::semitrailer
                                       : truck_model::VehicleConfiguration::tractorOnly;
}

// Feeds one phase with its clock shifted by `offset`: samples, lidar, the
// total-mass estimate once per second while coupled, a poll per sample, and
// `after(rawTime, clockTime, pollResult)` after each poll. Returns the wall
// time spent in the scheme's calls [s].
template <class Scheme, class After>
double feedPhase(Scheme& scheme, const SwitchingPhase& phase, const PhaseData& d, double offset,
                 double tractorMass, const After& after) {
    const bool coupled = phase.semitrailerMass > 0.0;
    const double trueTotal = tractorMass + phase.semitrailerMass;
    std::size_t packet = 0;
    double nextMass = 30.0;
    double seconds = 0.0;
    for (const auto& raw : d.drive.segment.samples) {
        auto sample = raw;
        sample.time += offset;
        const auto clock = std::chrono::steady_clock::now();
        scheme.addSample(sample);
        while (packet < d.drive.segment.lidar.size() &&
               d.drive.segment.lidar[packet].arrivalTime <= raw.time) {
            auto lidar = d.drive.segment.lidar[packet++];
            lidar.arrivalTime += offset;
            scheme.addLidar(lidar);
        }
        if (coupled && raw.time >= nextMass) {
            scheme.setTotalMass(totalMassEstimate(trueTotal, raw.time));
            nextMass += 1.0;
        }
        const auto update = scheme.poll(sample.time);
        seconds += secondsSince(clock);
        after(raw.time, sample.time, update);
    }
    return seconds;
}

void recordTrace(SwitchingResult& result, double& lastRecord, double time,
                 const truck_model::CorneringStiffness& stiffness, const PhaseData& d,
                 bool coupled) {
    if (time - lastRecord < 1.0) {
        return;
    }
    lastRecord = time;
    result.time.push_back(time);
    result.front.push_back(percent(stiffness.tractorFront, d.stiffness.tractorFront));
    result.rear.push_back(percent(stiffness.tractorRear, d.stiffness.tractorRear));
    result.semitrailer.push_back(coupled ? percent(stiffness.semitrailer, d.stiffness.semitrailer)
                                         : std::numeric_limits<double>::quiet_NaN());
}

SwitchingPhaseResult startPhase(const SwitchingPhase& phase, const PhaseData& d, double offset) {
    SwitchingPhaseResult result;
    result.name = phase.name;
    result.coupled = phase.semitrailerMass > 0.0;
    result.start = offset;
    result.firstBatch = std::numeric_limits<double>::quiet_NaN();
    result.firstData = std::numeric_limits<double>::quiet_NaN();
    const auto floor = predictionErrors(d.validation.runs, d.equivalent, 2.0, 0.5);
    result.floorLateral = floor.lateral.back();
    result.floorArticulation = floor.articulation.back() * kToDeg;
    return result;
}

bool dataBased(const std::optional<truck_model::OnlineIdentifierUpdate>& update) {
    return update && (update->steadyStateUsed || update->windowUsed);
}

SwitchingResult runIdentifier(const std::vector<SwitchingPhase>& phases,
                              const std::vector<PhaseData>& data,
                              const truck_model::OnlineIdentifierConfig& config) {
    const auto nominal = studyGeometry(18000.0);
    truck_model::OnlineStiffnessIdentifier identifier(nominal, configurationOf(phases.front()),
                                                      config);
    SwitchingResult result;
    double offset = 0.0;
    double lastRecord = -1.0;
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const auto& phase = phases[p];
        const auto& d = data[p];
        const bool coupled = phase.semitrailerMass > 0.0;
        identifier.setConfiguration(configurationOf(phase));
        const auto before = identifier.status();
        auto phaseResult = startPhase(phase, d, offset);
        bool early = false;
        phaseResult.computeSeconds = feedPhase(
            identifier, phase, d, offset, nominal.m1,
            [&](double raw, double clock,
                const std::optional<truck_model::OnlineIdentifierUpdate>& update) {
                if (std::isnan(phaseResult.firstData) && dataBased(update)) {
                    phaseResult.firstData = raw;
                }
                if (!early && raw >= 60.0) {
                    phaseResult.early = point(d, identifier.parameters(), coupled);
                    early = true;
                }
                recordTrace(result, lastRecord, clock, identifier.status().stiffness, d, coupled);
            });
        phaseResult.end = point(d, identifier.parameters(), coupled);
        const auto& status = identifier.status();
        phaseResult.appliedMass = coupled ? status.semitrailerMass : 0.0;
        phaseResult.payloadChanges = status.payloadChanges - before.payloadChanges;
        phaseResult.windowSolves = status.windowSolves - before.windowSolves;
        phaseResult.windowAccepted = status.windowAccepted - before.windowAccepted;
        result.phases.push_back(phaseResult);
        offset += phase.duration + 60.0;
    }
    {
        const auto& phase = phases.back();
        const bool coupled = phase.semitrailerMass > 0.0;
        truck_model::OnlineStiffnessIdentifier control(
            studyGeometry(coupled ? phase.semitrailerMass : 18000.0), configurationOf(phase), config);
        const auto& d = data.back();
        std::size_t packet = 0;
        for (const auto& sample : d.drive.segment.samples) {
            control.addSample(sample);
            while (packet < d.drive.segment.lidar.size() &&
                   d.drive.segment.lidar[packet].arrivalTime <= sample.time) {
                control.addLidar(d.drive.segment.lidar[packet++]);
            }
            (void)control.poll(sample.time);
        }
        result.lastPhaseExactMass = point(d, control.parameters(), coupled);
    }
    return result;
}

// What one control cycle of the periodic scheme and of the hybrid published.
struct HybridCycle {
    std::optional<truck_model::PeriodicDirectUpdate> periodic;
    std::optional<truck_model::OnlineIdentifierUpdate> identifier;
};

// The periodic direct scheme and the hybrid "PSO first" scheme on one feed:
// the hybrid owns this periodic scheme and an online identifier, both fed
// every input; within each phase it publishes the identifier's updates until
// the periodic scheme publishes a batch (one that passed the gates), then the
// periodic scheme's.
class PeriodicAndHybrid {
public:
    PeriodicAndHybrid(const truck_model::Parameters& nominal,
                      truck_model::VehicleConfiguration configuration,
                      const truck_model::PeriodicDirectConfig& periodicConfig,
                      const truck_model::OnlineIdentifierConfig& identifierConfig)
        : periodic_(nominal, configuration, periodicConfig),
          identifier_(nominal, configuration, identifierConfig) {}

    void setConfiguration(truck_model::VehicleConfiguration configuration) {
        periodic_.setConfiguration(configuration);
        identifier_.setConfiguration(configuration);
        psoInCharge_ = false;
    }
    void setTotalMass(double totalMass) {
        timed(periodicSeconds_, [&] { periodic_.setTotalMass(totalMass); });
        timed(identifierSeconds_, [&] { identifier_.setTotalMass(totalMass); });
    }
    void addSample(const truck_model::LateralSample& sample) {
        timed(periodicSeconds_, [&] { periodic_.addSample(sample); });
        timed(identifierSeconds_, [&] { identifier_.addSample(sample); });
    }
    void addLidar(const truck_model::LidarPacket& packet) {
        timed(periodicSeconds_, [&] { periodic_.addLidar(packet); });
        timed(identifierSeconds_, [&] { identifier_.addLidar(packet); });
    }
    HybridCycle poll(double time) {
        HybridCycle cycle;
        timed(periodicSeconds_, [&] { cycle.periodic = periodic_.poll(time); });
        timed(identifierSeconds_, [&] { cycle.identifier = identifier_.poll(time); });
        psoInCharge_ = psoInCharge_ || (cycle.periodic && cycle.periodic->fromBatch);
        return cycle;
    }

    [[nodiscard]] const truck_model::PeriodicDirectIdentifier& periodic() const { return periodic_; }
    [[nodiscard]] const truck_model::OnlineStiffnessIdentifier& identifier() const {
        return identifier_;
    }
    [[nodiscard]] bool psoInCharge() const { return psoInCharge_; }
    // The hybrid's published stiffness with the vehicle of the member in charge.
    [[nodiscard]] truck_model::Parameters hybridParameters() const {
        return psoInCharge_ ? periodic_.parameters() : identifier_.parameters();
    }
    [[nodiscard]] double periodicSeconds() const { return periodicSeconds_; }
    [[nodiscard]] double identifierSeconds() const { return identifierSeconds_; }

private:
    template <class Call>
    static void timed(double& seconds, const Call& call) {
        const auto start = std::chrono::steady_clock::now();
        call();
        seconds += secondsSince(start);
    }

    truck_model::PeriodicDirectIdentifier periodic_;
    truck_model::OnlineStiffnessIdentifier identifier_;
    bool psoInCharge_{};
    double periodicSeconds_{};
    double identifierSeconds_{};
};

void runPeriodicAndHybrid(const std::vector<SwitchingPhase>& phases,
                          const std::vector<PhaseData>& data,
                          const truck_model::OnlineIdentifierConfig& identifierConfig,
                          const truck_model::PeriodicDirectConfig& periodicConfig,
                          SwitchingResult& periodic, SwitchingResult& hybrid) {
    const auto nominal = studyGeometry(18000.0);
    PeriodicAndHybrid scheme(nominal, configurationOf(phases.front()), periodicConfig,
                             identifierConfig);
    double offset = 0.0;
    double lastPeriodic = -1.0;
    double lastHybrid = -1.0;
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const auto& phase = phases[p];
        const auto& d = data[p];
        const bool coupled = phase.semitrailerMass > 0.0;
        scheme.setConfiguration(configurationOf(phase));
        const auto before = scheme.periodic().status();
        const auto identifierBefore = scheme.identifier().status();
        const double periodicSeconds = scheme.periodicSeconds();
        const double identifierSeconds = scheme.identifierSeconds();
        auto periodicPhase = startPhase(phase, d, offset);
        auto hybridPhase = periodicPhase;
        bool early = false;
        std::size_t published = before.batches;
        std::size_t gated = before.gatedBatches;
        (void)feedPhase(scheme, phase, d, offset, nominal.m1,
                        [&](double raw, double clock, const HybridCycle& cycle) {
            const auto& status = scheme.periodic().status();
            if (status.batches + status.gatedBatches > published + gated) {
                const bool passed = status.batches > published;
                published = status.batches;
                gated = status.gatedBatches;
                periodicPhase.longestBatchSeconds =
                    std::max(periodicPhase.longestBatchSeconds, status.lastBatchComputeSeconds);
                if (passed && std::isnan(periodicPhase.firstBatch)) {
                    periodicPhase.firstBatch = raw;
                }
                periodicPhase.batchResults.push_back(batchOf(status, nominal,
                                                             scheme.periodic().parameters(),
                                                             coupled, raw, passed, d));
            }
            if (std::isnan(hybridPhase.firstData) &&
                (scheme.psoInCharge() || dataBased(cycle.identifier))) {
                hybridPhase.firstData = raw;
            }
            if (std::isnan(hybridPhase.firstBatch) && scheme.psoInCharge()) {
                hybridPhase.firstBatch = raw;
            }
            if (!early && raw >= 60.0) {
                periodicPhase.early = point(d, scheme.periodic().parameters(), coupled);
                hybridPhase.early = point(d, scheme.hybridParameters(), coupled);
                early = true;
            }
            recordTrace(periodic, lastPeriodic, clock, scheme.periodic().status().stiffness, d,
                        coupled);
            recordTrace(hybrid, lastHybrid, clock,
                        truck_model::stiffnessOf(scheme.hybridParameters()), d, coupled);
        });
        periodicPhase.end = point(d, scheme.periodic().parameters(), coupled);
        hybridPhase.end = point(d, scheme.hybridParameters(), coupled);
        const auto& status = scheme.periodic().status();
        const auto& identifierStatus = scheme.identifier().status();
        periodicPhase.firstData = periodicPhase.firstBatch;
        periodicPhase.computeSeconds = scheme.periodicSeconds() - periodicSeconds;
        periodicPhase.appliedMass = coupled ? status.semitrailerMass : 0.0;
        periodicPhase.batches = status.batches - before.batches;
        periodicPhase.gatedBatches = status.gatedBatches - before.gatedBatches;
        periodicPhase.batchSeconds = status.batchComputeSeconds - before.batchComputeSeconds;
        periodicPhase.collectedSegments = status.collectedSegments;
        periodicPhase.collectedSeconds = status.collectedSeconds;
        hybridPhase.computeSeconds = periodicPhase.computeSeconds +
                                     scheme.identifierSeconds() - identifierSeconds;
        hybridPhase.appliedMass = coupled ? scheme.hybridParameters().m2 : 0.0;
        hybridPhase.payloadChanges = identifierStatus.payloadChanges - identifierBefore.payloadChanges;
        hybridPhase.windowSolves = identifierStatus.windowSolves - identifierBefore.windowSolves;
        hybridPhase.windowAccepted =
            identifierStatus.windowAccepted - identifierBefore.windowAccepted;
        hybridPhase.batches = periodicPhase.batches;
        hybridPhase.gatedBatches = periodicPhase.gatedBatches;
        hybridPhase.batchSeconds = periodicPhase.batchSeconds;
        hybridPhase.longestBatchSeconds = periodicPhase.longestBatchSeconds;
        hybridPhase.collectedSegments = periodicPhase.collectedSegments;
        hybridPhase.collectedSeconds = periodicPhase.collectedSeconds;
        periodic.phases.push_back(periodicPhase);
        hybrid.phases.push_back(hybridPhase);
        offset += phase.duration + 60.0;
    }
}

}  // namespace

std::vector<SwitchingPhase> defaultSwitchingPhases(bool quick) {
    const double scale = quick ? 0.25 : 1.0;
    return {{"tractor alone", 0.0, 600.0 * scale, 200},
            {"18 t semitrailer", 18000.0, 1200.0 * scale, 300},
            {"tractor alone", 0.0, 600.0 * scale, 400},
            {"30 t semitrailer", 30000.0, 1200.0 * scale, 500}};
}

double totalMassEstimate(double trueTotalMass, double t) {
    if (t < 30.0) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    const double bias = 0.03 + 0.12 * std::exp(-(t - 30.0) / 60.0);
    const double ripple = 0.01 * std::sin(0.7 * t) * std::cos(1.3 * t);
    return trueTotalMass * (1.0 + bias + ripple);
}

SwitchingResult runSwitchingScenario(
    const std::vector<SwitchingPhase>& phases,
    const SensorConfig& production,
    const truck_model::OnlineIdentifierConfig& config) {
    return runIdentifier(phases, simulatePhases(phases, production, false), config);
}

SwitchingComparison runSwitchingComparison(
    const std::vector<SwitchingPhase>& phases,
    const SensorConfig& production,
    const truck_model::OnlineIdentifierConfig& identifierConfig,
    const truck_model::PeriodicDirectConfig& periodicConfig,
    bool flatRoad) {
    const auto data = simulatePhases(phases, production, flatRoad);
    SwitchingComparison comparison;
    comparison.identifier = runIdentifier(phases, data, identifierConfig);
    runPeriodicAndHybrid(phases, data, identifierConfig, periodicConfig, comparison.periodic,
                         comparison.hybrid);
    return comparison;
}

}  // namespace stiffness_study
