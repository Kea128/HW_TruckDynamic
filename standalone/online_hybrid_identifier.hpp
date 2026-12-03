// online_hybrid_identifier.hpp
//
// "PSO first" online identification of the axle cornering stiffnesses
// (docs/5, section 9.11): the periodic PSO batch of periodic_pso_identifier.hpp
// wherever its results can be trusted, the online identifier of
// online_stiffness_identifier.hpp everywhere else. Both run on the same inputs
// all the time. Within each configuration phase (since the last configuration
// change or the construction) the identifier's updates are published until
// the PSO identifier publishes a batch result, which it does only for batches
// that pass its result gates (accelerometer normalized residual, Gauss-Newton
// 1 sigma); from then on the PSO identifier's updates are published. The
// identifier keeps running meanwhile, so that its memory stays current for
// the next phase and the next power-up.
//
// Asynchronously the members' jobs are taken, run and handed back separately;
// one control cycle:
//   hybrid.setConfiguration(state);  // then setTotalMass, addSample, addLidar
//   if (auto job = hybrid.takeBatchJob()) { post *job to a worker; }
//   if (auto job = hybrid.takeWindowJob(now)) { post *job to a worker; }
//   hand back the outcomes that are ready (handBackBatch, handBackWindow);
//   if (const auto update = hybrid.publish(now)) { use update->stiffness; }
// setConfiguration() must come before addSample() and addLidar() of the same
// cycle (a change clears what the members have collected), takeWindowJob(now)
// before publish(now). poll() does all of it in one call.
//
// Threading: an identifier belongs to one thread, the control task; none of
// its members may be called concurrently. runBatchJob() and runWindowJob() are
// static and read only their argument, so jobs may run on any thread, also
// several at once, while the control task goes on; pass jobs and outcomes
// between the threads with your own synchronization.
//
// C++17 standard library only, header only, no early return, no exceptions:
// the members reject and count invalid input; an invalid configuration or
// vehicle is reported by validationError(), and then nothing is accepted or
// published.
#pragma once

#include "online_stiffness_identifier.hpp"
#include "periodic_pso_identifier.hpp"

#include <cstddef>
#include <limits>
#include <optional>
#include <sstream>
#include <string>

namespace csi {

enum class HybridSource { identifier, pso };

struct HybridConfig {
    PeriodicPsoConfig pso{};
    OnlineIdentifierConfig identifier{};

    // Empty when both members' configurations are usable and they apply the
    // same semitrailer mass (S40b): equal clamps and load-change threshold.
    [[nodiscard]] std::string validationError() const;
};

struct HybridUpdate {
    double time{};  // as passed to poll() or publish() [s]
    VehicleConfiguration configuration{};
    Stiffness stiffness{};  // semitrailer zero alone
    HybridSource source{};
    bool handover{};  // the first PSO publication of this phase
};

struct HybridStatus {
    VehicleConfiguration configuration{};
    HybridSource source{HybridSource::identifier};  // in charge in this phase
    Stiffness stiffness{};                          // last published
    // When the PSO identifier took over in this phase; NaN before. [s]
    double handoverTime{std::numeric_limits<double>::quiet_NaN()};
    std::size_t publications{};
    std::size_t psoPublications{};
    std::size_t identifierPublications{};
    std::size_t configurationChanges{};
};

class HybridOnlineIdentifier {
public:
    // `vehicle`: the tractor and the nominal semitrailer, as for the members;
    // `memory` goes to the online identifier.
    HybridOnlineIdentifier(const Vehicle& vehicle, VehicleConfiguration configuration,
                           const HybridConfig& config = HybridConfig{},
                           const OnlineIdentifierMemory& memory = OnlineIdentifierMemory{});

    // Empty when the configuration and the vehicle are usable.
    [[nodiscard]] const std::string& validationError() const { return validationError_; }

    // Forwarded to both members. A configuration change starts a new phase
    // with the identifier in charge.
    void setConfiguration(VehicleConfiguration configuration);
    void setTotalMass(double totalMass);
    void addSample(const Sample& sample);
    void addLidar(const LidarPacket& packet);

    // The due batch and window solve inside the call, then publish(time).
    [[nodiscard]] std::optional<HybridUpdate> poll(double time);

    [[nodiscard]] std::optional<PeriodicPsoJob> takeBatchJob();
    // Thread-safe: any thread, also several at once; reads only `job`.
    [[nodiscard]] static PeriodicPsoOutcome runBatchJob(const PeriodicPsoJob& job);
    void handBackBatch(const PeriodicPsoOutcome& outcome);
    // Before publish(time) of the same cycle.
    [[nodiscard]] std::optional<OnlineWindowJob> takeWindowJob(double time);
    // Thread-safe: any thread, also several at once; reads only `job`.
    [[nodiscard]] static OnlineWindowOutcome runWindowJob(const OnlineWindowJob& job);
    void handBackWindow(const OnlineWindowOutcome& outcome);
    // Both members publish; the update of the member in charge is passed on.
    [[nodiscard]] std::optional<HybridUpdate> publish(double time);

    [[nodiscard]] const HybridStatus& status() const { return status_; }
    // Vehicle of the member in charge: the applied semitrailer mass; m2 and
    // i2 zero alone.
    [[nodiscard]] Vehicle vehicle() const;
    // The online identifier's memory, to be stored at power-down and passed
    // to the constructor or importMemory() at the next start.
    [[nodiscard]] OnlineIdentifierMemory memory() const { return identifier_.memory(); }
    void importMemory(const OnlineIdentifierMemory& memory);

    [[nodiscard]] const PeriodicPsoIdentifier& pso() const { return pso_; }
    [[nodiscard]] const OnlineStiffnessIdentifier& identifier() const { return identifier_; }

private:
    [[nodiscard]] bool usable() const { return validationError_.empty(); }

    std::string validationError_;
    PeriodicPsoIdentifier pso_;
    OnlineStiffnessIdentifier identifier_;
    HybridStatus status_{};
};

// ---- Implementation ---------------------------------------------------------

namespace detail {

inline std::string sameMassRules(const HybridConfig& config) {
    const bool same =
        config.pso.minimumSemitrailerMass == config.identifier.minimumSemitrailerMass &&
        config.pso.maximumSemitrailerMass == config.identifier.maximumSemitrailerMass &&
        config.pso.loadChangeThreshold == config.identifier.loadChangeThreshold;
    return same ? std::string()
                : std::string("the members must apply the same semitrailer mass: equal "
                              "minimumSemitrailerMass, maximumSemitrailerMass and "
                              "loadChangeThreshold; ");
}

inline std::string prefixed(const char* member, const std::string& errors) {
    return errors.empty() ? errors : member + errors;
}

}  // namespace detail

inline std::string HybridConfig::validationError() const {
    return detail::prefixed("pso: ", pso.validationError()) +
           detail::prefixed("identifier: ", identifier.validationError()) +
           detail::sameMassRules(*this);
}

inline HybridOnlineIdentifier::HybridOnlineIdentifier(const Vehicle& vehicle,
                                                      VehicleConfiguration configuration,
                                                      const HybridConfig& config,
                                                      const OnlineIdentifierMemory& memory)
    : pso_(vehicle, configuration, config.pso),
      identifier_(vehicle, configuration, config.identifier, memory) {
    std::ostringstream errors;
    errors << detail::prefixed("pso: ", pso_.validationError())
           << detail::prefixed("identifier: ", identifier_.validationError())
           << detail::sameMassRules(config);
    validationError_ = errors.str();
    status_.configuration = configuration;
}

inline void HybridOnlineIdentifier::setConfiguration(VehicleConfiguration configuration) {
    if (usable() && configuration != status_.configuration) {
        pso_.setConfiguration(configuration);
        identifier_.setConfiguration(configuration);
        status_.configuration = configuration;
        status_.source = HybridSource::identifier;
        status_.handoverTime = std::numeric_limits<double>::quiet_NaN();
        ++status_.configurationChanges;
    }
}

inline void HybridOnlineIdentifier::setTotalMass(double totalMass) {
    if (usable()) {
        pso_.setTotalMass(totalMass);
        identifier_.setTotalMass(totalMass);
    }
}

inline void HybridOnlineIdentifier::addSample(const Sample& sample) {
    if (usable()) {
        pso_.addSample(sample);
        identifier_.addSample(sample);
    }
}

inline void HybridOnlineIdentifier::addLidar(const LidarPacket& packet) {
    if (usable()) {
        pso_.addLidar(packet);
        identifier_.addLidar(packet);
    }
}

inline std::optional<PeriodicPsoJob> HybridOnlineIdentifier::takeBatchJob() {
    return usable() ? pso_.takeJob() : std::nullopt;
}

inline PeriodicPsoOutcome HybridOnlineIdentifier::runBatchJob(const PeriodicPsoJob& job) {
    return PeriodicPsoIdentifier::runJob(job);
}

inline void HybridOnlineIdentifier::handBackBatch(const PeriodicPsoOutcome& outcome) {
    if (usable()) {
        pso_.handBack(outcome);
    }
}

inline std::optional<OnlineWindowJob> HybridOnlineIdentifier::takeWindowJob(double time) {
    return usable() ? identifier_.takeJob(time) : std::nullopt;
}

inline OnlineWindowOutcome HybridOnlineIdentifier::runWindowJob(const OnlineWindowJob& job) {
    return OnlineStiffnessIdentifier::runJob(job);
}

inline void HybridOnlineIdentifier::handBackWindow(const OnlineWindowOutcome& outcome) {
    if (usable()) {
        identifier_.handBack(outcome);
    }
}

inline std::optional<HybridUpdate> HybridOnlineIdentifier::publish(double time) {
    std::optional<HybridUpdate> update;
    if (usable()) {
        const auto fromPso = pso_.publish(time);
        const auto fromIdentifier = identifier_.publish(time);
        // The PSO identifier publishes batch results only when they pass its
        // gates, and fromBatch stays false until the first one of a phase.
        const bool handover =
            status_.source == HybridSource::identifier && fromPso && fromPso->fromBatch;
        if (handover) {
            status_.source = HybridSource::pso;
            status_.handoverTime = time;
        }
        if (status_.source == HybridSource::pso && fromPso) {
            update = HybridUpdate{time, fromPso->configuration, fromPso->stiffness,
                                  HybridSource::pso, handover};
            ++status_.psoPublications;
        } else if (status_.source == HybridSource::identifier && fromIdentifier) {
            update = HybridUpdate{time, fromIdentifier->configuration, fromIdentifier->stiffness,
                                  HybridSource::identifier, false};
            ++status_.identifierPublications;
        }
        if (update) {
            status_.stiffness = update->stiffness;
            ++status_.publications;
        }
    }
    return update;
}

inline std::optional<HybridUpdate> HybridOnlineIdentifier::poll(double time) {
    const auto batch = takeBatchJob();
    if (batch) {
        handBackBatch(runBatchJob(*batch));
    }
    const auto window = takeWindowJob(time);
    if (window) {
        handBackWindow(runWindowJob(*window));
    }
    return publish(time);
}

inline Vehicle HybridOnlineIdentifier::vehicle() const {
    return status_.source == HybridSource::pso ? pso_.vehicle() : identifier_.vehicle();
}

inline void HybridOnlineIdentifier::importMemory(const OnlineIdentifierMemory& memory) {
    if (usable()) {
        identifier_.importMemory(memory);
    }
}

}  // namespace csi
