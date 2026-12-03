// periodic_pso_identifier.hpp
//
// The identification of cornering_stiffness_identifier.hpp run online as a
// periodic batch (docs/5, section 9.10). The incoming record is cut into
// segments that start with steady straight running, detected from the
// measured signals; once batchPeriod seconds of new segments have been
// collected in the current configuration, the identification (with the
// semitrailer on (K27), alone on (S37b)) runs on the newest ones and its
// result is published as is if it passes the result gates (accelerometer
// normalized residual, Gauss-Newton 1 sigma). Before the first published
// batch of a configuration the start value is the last published batch in
// that configuration carried to the current loads (S40a), or the tyre-data
// prior; a coupled semitrailer always starts from the prior. The semitrailer
// mass comes from a total-mass estimate (S40b), and the published value
// follows a load change by (S40) until the next batch.
//
// One batch takes seconds, too long for a control cycle on a vehicle:
// takeJob() snapshots a due batch, runJob() computes it, handBack() applies
// the outcome. poll() does the three in one call, as the reference
// implementation does.
//
// Threading: an identifier belongs to one thread, the control task; none of
// its members may be called concurrently. runJob() is static and reads only
// its argument, so jobs may run on any thread while the control task goes on;
// pass jobs and outcomes between the threads with your own synchronization.
//
// C++17 standard library only, header only, no early return, no exceptions:
// invalid samples, packets and masses are rejected and counted in the status;
// an invalid configuration or vehicle is reported by validationError(), and
// then nothing is accepted or published.
#pragma once

#include "cornering_stiffness_identifier.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace csi {

// Defaults of docs/5 section 9.10.
struct PeriodicPsoConfig {
    Config direct{};
    // Straight running over the last direct.leadIn seconds: standard
    // deviations of the steering, yaw rate and accelerometer (about 2.5 times
    // the sensor noise, so that noise alone passes), and the mean yaw rate
    // within straightYawRateLevel of yawRateReference (a standstill gyro bias).
    double straightSteeringStd{0.1 * 0.017453292519943295};   // [rad]
    double straightYawRateStd{0.25 * 0.017453292519943295};   // [rad/s]
    double straightAccelerationStd{0.12};                     // [m/s^2]
    double straightYawRateLevel{0.2 * 0.017453292519943295};  // [rad/s]
    double yawRateReference{0.0};                             // [rad/s]
    double minimumSpeed{5.0};           // segment samples [m/s]
    double segmentLength{60.0};         // including the lead-in [s]
    double minimumSegmentLength{10.0};  // shorter segments are dropped [s]
    double batchPeriod{120.0};          // new segment time between batches [s]
    std::size_t minimumSegments{3};
    std::size_t maximumSegments{20};    // newest used per batch
    StiffnessPriorConfig prior{};       // start values and load transfer
    // The semitrailer mass follows the total-mass estimate (S40b) when an
    // axle load moves by loadChangeThreshold; a change of m2 by
    // payloadResetThreshold after the first estimate of a coupling is a
    // loading event and discards the segments.
    double loadChangeThreshold{0.05};
    double payloadResetThreshold{0.2};
    double minimumSemitrailerMass{2000.0};   // [kg]
    double maximumSemitrailerMass{50000.0};  // [kg]
    // Result gates: a batch is published only if its accelerometer normalized
    // residual is at most maximumAccelerometerResidual (when the accelerometer
    // is used; a road bank or another unmodelled lateral force raises it well
    // above 1) and the Gauss-Newton relative 1 sigma of every identified
    // stiffness (C1f, C1r, and C2r with the semitrailer) is at most
    // maximumRelativeStd (NaN fails). +infinity disables a gate.
    double maximumAccelerometerResidual{1.2};
    double maximumRelativeStd{0.013};

    // Empty when usable.
    [[nodiscard]] std::string validationError() const;
};

struct PeriodicPsoUpdate {
    double time{};  // as passed to poll() or publish() [s]
    VehicleConfiguration configuration{};
    Stiffness stiffness{};  // semitrailer zero alone
    bool fromBatch{};       // false: start value
};

struct PeriodicPsoStatus {
    VehicleConfiguration configuration{};
    double semitrailerMass{};  // applied m2, zero alone [kg]
    Stiffness stiffness{};     // published
    bool fromBatch{};
    std::size_t storedSegments{};
    double pendingSeconds{};   // new segment time since the last batch [s]
    // Since the last coupling change: segments kept and their time [s].
    std::size_t collectedSegments{};
    double collectedSeconds{};
    std::size_t batches{};           // results published
    std::size_t failedBatches{};     // no result: the published value was kept
    std::size_t gatedBatches{};      // result failed a gate: not published
    std::size_t discardedBatches{};  // handed back too late, see handBack()
    double batchComputeSeconds{};    // wall time of every batch handed back [s]
    double lastBatchComputeSeconds{};
    Result lastResult{};             // of the last batch with a result, published or gated
    std::string lastFailure;         // message of the last failed batch
    // Increments on every configuration change and every payload reset.
    std::uint64_t generation{};
    std::size_t rejectedSamples{};  // non-finite, or not later than the previous one
    std::size_t rejectedPackets{};  // non-finite
    std::size_t rejectedMasses{};   // non-finite, <= 0, or loads / prior not computable
};

// A due batch, self-contained: everything runJob() needs and handBack() checks.
struct PeriodicPsoJob {
    std::uint64_t generation{};
    std::uint64_t sequence{};  // 1, 2, ... in the order the jobs were taken
    VehicleConfiguration configuration{};
    Vehicle vehicle{};         // with the applied semitrailer mass
    Vec3 loads{};              // axle loads of `vehicle` in `configuration` [N]
    Config direct{};
    std::vector<Segment> segments;
};

struct PeriodicPsoOutcome {
    std::uint64_t generation{};
    std::uint64_t sequence{};
    VehicleConfiguration configuration{};
    Vec3 loads{};  // of the job [N]
    Result result;
    double computeSeconds{};  // wall time of runJob() [s]
};

class PeriodicPsoIdentifier {
public:
    // `vehicle`: the tractor and the nominal semitrailer, used until a mass
    // estimate arrives; both configurations must be representable.
    PeriodicPsoIdentifier(const Vehicle& vehicle, VehicleConfiguration configuration,
                          const PeriodicPsoConfig& config = PeriodicPsoConfig{});

    // Empty when the configuration and the vehicle are usable.
    [[nodiscard]] const std::string& validationError() const { return validationError_; }

    // A change discards the segments, restarts from the start value and
    // starts a new generation.
    void setConfiguration(VehicleConfiguration configuration);
    // Total-mass estimate [kg]; ignored alone. Feed only estimates made after
    // the last coupling change.
    void setTotalMass(double totalMass);
    // Sample times must strictly increase, also across configuration changes.
    void addSample(const Sample& sample);
    // Ignored while the tractor runs alone.
    void addLidar(const LidarPacket& packet);

    // A due batch runs inside this call (takeJob, runJob, handBack), then
    // publish(time).
    [[nodiscard]] std::optional<PeriodicPsoUpdate> poll(double time);

    // The snapshot of a due batch; the pending segment time restarts.
    [[nodiscard]] std::optional<PeriodicPsoJob> takeJob();
    // Thread-safe: any thread, also several at once; reads only `job`.
    [[nodiscard]] static PeriodicPsoOutcome runJob(const PeriodicPsoJob& job);
    // Discards an outcome of an older generation, or one taken before an
    // outcome already handed back. A result that fails a gate is counted and
    // kept in lastResult only. A passing result is carried to the current
    // loads by (S40) when they moved by loadChangeThreshold since its
    // snapshot, then published and remembered for its configuration. A failed
    // batch keeps the published value.
    void handBack(const PeriodicPsoOutcome& outcome);
    // The start value after the construction and after each configuration
    // change, then each published batch result and each applied mass estimate.
    [[nodiscard]] std::optional<PeriodicPsoUpdate> publish(double time);

    [[nodiscard]] const PeriodicPsoStatus& status() const { return status_; }
    // Current vehicle with the applied semitrailer mass; m2 and i2 zero alone.
    [[nodiscard]] Vehicle vehicle() const;

private:
    struct Remembered {
        bool valid{};
        Vec3 loads{};
        Stiffness stiffness{};
    };

    [[nodiscard]] bool coupled() const {
        return configuration_ == VehicleConfiguration::semitrailer;
    }
    [[nodiscard]] bool straightRecently() const;
    [[nodiscard]] bool passesGates(const Result& result) const;
    // (S40): a coupled stiffness triple from the loads `from` to `to`.
    [[nodiscard]] Stiffness carried(const Stiffness& stiffness, const Vec3& from,
                                    const Vec3& to) const;
    void closeSegment();
    void dropSegments();
    void restart();

    PeriodicPsoConfig config_{};
    std::string validationError_;
    Vehicle nominal_{};
    Vehicle vehicle_{};
    Vec3 loads_{};
    VehicleConfiguration configuration_{};
    // Last batch result per configuration: [tractorOnly, semitrailer].
    std::array<Remembered, 2> remembered_{};
    std::deque<Sample> recent_;
    double lastSampleTime_{-std::numeric_limits<double>::infinity()};
    std::deque<LidarPacket> lidar_;
    bool collecting_{};
    Segment current_;
    std::deque<Segment> segments_;
    PeriodicPsoStatus status_{};
    // A mass estimate has been applied since the last coupling change.
    bool massApplied_{};
    bool announce_{};
    std::uint64_t jobsTaken_{};
    std::uint64_t newestHandedBack_{};
};

// ---- Implementation ---------------------------------------------------------

inline std::string PeriodicPsoConfig::validationError() const {
    std::ostringstream errors;
    errors << direct.validationError() << prior.validationError();
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and > 0; ";
        }
    };
    const auto nonNegative = [&errors](double value, const char* name) {
        if (!(value >= 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and >= 0; ";
        }
    };
    positive(straightSteeringStd, "straightSteeringStd");
    positive(straightYawRateStd, "straightYawRateStd");
    positive(straightAccelerationStd, "straightAccelerationStd");
    positive(straightYawRateLevel, "straightYawRateLevel");
    if (!std::isfinite(yawRateReference)) {
        errors << "yawRateReference must be finite; ";
    }
    positive(minimumSpeed, "minimumSpeed");
    positive(segmentLength, "segmentLength");
    positive(minimumSegmentLength, "minimumSegmentLength");
    if (!(segmentLength > direct.leadIn) || !(minimumSegmentLength > direct.leadIn)) {
        errors << "segments must be longer than the lead-in; ";
    }
    positive(batchPeriod, "batchPeriod");
    if (minimumSegments == 0 || maximumSegments < minimumSegments) {
        errors << "need 0 < minimumSegments <= maximumSegments; ";
    }
    nonNegative(loadChangeThreshold, "loadChangeThreshold");
    nonNegative(payloadResetThreshold, "payloadResetThreshold");
    positive(minimumSemitrailerMass, "minimumSemitrailerMass");
    if (!(maximumSemitrailerMass >= minimumSemitrailerMass) ||
        !std::isfinite(maximumSemitrailerMass)) {
        errors << "maximumSemitrailerMass must be finite and >= minimumSemitrailerMass; ";
    }
    if (!(maximumAccelerometerResidual > 0.0)) {
        errors << "maximumAccelerometerResidual must be > 0 (+infinity disables the gate); ";
    }
    if (!(maximumRelativeStd > 0.0)) {
        errors << "maximumRelativeStd must be > 0 (+infinity disables the gate); ";
    }
    return errors.str();
}

inline PeriodicPsoIdentifier::PeriodicPsoIdentifier(const Vehicle& vehicle,
                                                    VehicleConfiguration configuration,
                                                    const PeriodicPsoConfig& config)
    : config_(config), nominal_(vehicle), vehicle_(vehicle), configuration_(configuration) {
    std::ostringstream errors;
    errors << config_.validationError()
           << CorneringStiffnessIdentifier::vehicleError(nominal_,
                                                         VehicleConfiguration::semitrailer);
    if (errors.str().empty()) {
        const auto loads = CorneringStiffnessIdentifier::axleLoads(nominal_);
        if (!(loads[0] > 0.0) || !(loads[1] > 0.0) || !(loads[2] > 0.0)) {
            errors << "the static axle loads (S6) of the nominal vehicle must be positive; ";
        } else {
            errors << buildStiffnessPrior(nominal_, config_.prior).message
                   << buildTractorOnlyPrior(nominal_, config_.prior).message;
        }
    }
    validationError_ = errors.str();
    status_.configuration = configuration_;
    if (validationError_.empty()) {
        loads_ = CorneringStiffnessIdentifier::axleLoads(vehicle_, configuration_);
        restart();
    }
}

inline Vehicle PeriodicPsoIdentifier::vehicle() const {
    Vehicle current = vehicle_;
    if (!coupled()) {
        current.m2 = 0.0;
        current.i2 = 0.0;
    }
    return current;
}

inline void PeriodicPsoIdentifier::dropSegments() {
    segments_.clear();
    current_ = Segment{};
    collecting_ = false;
    status_.storedSegments = 0;
    status_.pendingSeconds = 0.0;
}

// Start value: the last batch result in this configuration carried to the
// current loads (S40a), else the tyre-data prior; a coupled semitrailer always
// from the prior.
inline void PeriodicPsoIdentifier::restart() {
    const auto prior = coupled() ? buildStiffnessPrior(vehicle_, config_.prior)
                                 : buildTractorOnlyPrior(vehicle_, config_.prior);
    Stiffness start = prior.stiffness;
    const auto& remembered = remembered_[coupled() ? 1 : 0];
    if (remembered.valid) {
        const auto before = priorSlipPerLateralAcceleration(remembered.loads, config_.prior);
        const auto after = priorSlipPerLateralAcceleration(loads_, config_.prior);
        const double g = kStiffnessGravity;
        const double front = remembered.loads[0] / (g * remembered.stiffness.tractorFront) *
                             after[0] / before[0];
        const double rear = remembered.loads[1] / (g * remembered.stiffness.tractorRear) *
                            after[1] / before[1];
        start.tractorFront = loads_[0] / (g * front);
        start.tractorRear = loads_[1] / (g * rear);
    }
    status_.configuration = configuration_;
    status_.semitrailerMass = coupled() ? vehicle_.m2 : 0.0;
    status_.stiffness = start;
    status_.fromBatch = false;
    dropSegments();
    status_.collectedSegments = 0;
    status_.collectedSeconds = 0.0;
    massApplied_ = false;
    announce_ = true;
}

inline Stiffness PeriodicPsoIdentifier::carried(const Stiffness& c, const Vec3& from,
                                                const Vec3& to) const {
    const auto before = priorSlipPerLateralAcceleration(from, config_.prior);
    const auto after = priorSlipPerLateralAcceleration(to, config_.prior);
    const double g = kStiffnessGravity;
    Stiffness out;
    out.tractorFront = to[0] / (g * from[0] / (g * c.tractorFront) * after[0] / before[0]);
    out.tractorRear = to[1] / (g * from[1] / (g * c.tractorRear) * after[1] / before[1]);
    out.semitrailer = to[2] / (g * from[2] / (g * c.semitrailer) * after[2] / before[2]);
    return out;
}

inline void PeriodicPsoIdentifier::setConfiguration(VehicleConfiguration configuration) {
    if (validationError_.empty() && configuration != configuration_) {
        configuration_ = configuration;
        // The mass estimate before coupling describes the tractor alone.
        vehicle_ = nominal_;
        loads_ = CorneringStiffnessIdentifier::axleLoads(vehicle_, configuration_);
        recent_.clear();
        lidar_.clear();
        ++status_.generation;
        restart();
    }
}

inline void PeriodicPsoIdentifier::setTotalMass(double totalMass) {
    const bool valid = totalMass > 0.0 && std::isfinite(totalMass);
    if (validationError_.empty() && !valid) {
        ++status_.rejectedMasses;
    } else if (validationError_.empty() && coupled()) {
        Vehicle vehicle = nominal_;
        vehicle.m2 = std::clamp(totalMass - nominal_.m1, config_.minimumSemitrailerMass,
                                config_.maximumSemitrailerMass);
        vehicle.i2 = nominal_.i2 * vehicle.m2 / nominal_.m2;
        const auto newLoads = CorneringStiffnessIdentifier::axleLoads(vehicle);
        const auto usable = [](const Vec3& value) {
            return value[0] > 0.0 && value[1] > 0.0 && value[2] > 0.0 && std::isfinite(value[0]) &&
                   std::isfinite(value[1]) && std::isfinite(value[2]);
        };
        const auto relative = [](double a, double b) { return std::abs(a - b) / b; };
        if (!usable(newLoads)) {
            ++status_.rejectedMasses;
        } else if (!(std::max({relative(newLoads[0], loads_[0]), relative(newLoads[1], loads_[1]),
                               relative(newLoads[2], loads_[2])}) <
                     config_.loadChangeThreshold)) {
            // The published value follows the loads (S40) until the next batch.
            const Stiffness next = carried(status_.stiffness, loads_, newLoads);
            if (!usable({next.tractorFront, next.tractorRear, next.semitrailer})) {
                ++status_.rejectedMasses;
            } else {
                status_.stiffness = next;
                // A large change after the first estimate of this coupling is a
                // real loading event: the collected segments belong to the old
                // payload.
                if (massApplied_ &&
                    relative(vehicle.m2, vehicle_.m2) >= config_.payloadResetThreshold) {
                    dropSegments();
                    ++status_.generation;
                }
                vehicle_ = vehicle;
                loads_ = newLoads;
                status_.semitrailerMass = vehicle_.m2;
                massApplied_ = true;
                announce_ = true;
            }
        }
    }
}

// Straight running over the last leadIn seconds, see PeriodicPsoConfig.
inline bool PeriodicPsoIdentifier::straightRecently() const {
    bool straight = !recent_.empty();
    double start = 0.0;
    if (straight) {
        start = recent_.back().time - config_.direct.leadIn;
        straight = !(recent_.front().time > start + 1.0e-9);
    }
    std::array<double, 3> sum{};
    std::array<double, 3> squares{};
    std::size_t count = 0;
    for (std::size_t k = 0; k < recent_.size() && straight; ++k) {
        const auto& s = recent_[k];
        if (!(s.time < start - 1.0e-9)) {
            if (s.speed >= config_.minimumSpeed) {
                const std::array<double, 3> v{s.steering, s.yawRate, s.lateralAcceleration};
                for (std::size_t i = 0; i < 3; ++i) {
                    sum[i] += v[i];
                    squares[i] += v[i] * v[i];
                }
                ++count;
            } else {
                straight = false;
            }
        }
    }
    straight = straight && count >= 2;
    if (straight) {
        const double n = static_cast<double>(count);
        const auto stdOf = [&](std::size_t i) {
            return std::sqrt(std::max(squares[i] / n - (sum[i] / n) * (sum[i] / n), 0.0));
        };
        straight = stdOf(0) <= config_.straightSteeringStd &&
                   stdOf(1) <= config_.straightYawRateStd &&
                   stdOf(2) <= config_.straightAccelerationStd &&
                   std::abs(sum[1] / n - config_.yawRateReference) <= config_.straightYawRateLevel;
    }
    return straight;
}

inline bool PeriodicPsoIdentifier::passesGates(const Result& result) const {
    // The limits are > 0; +infinity passes everything, NaN fails a finite limit.
    const auto within = [](double value, double limit) {
        return std::isinf(limit) || value <= limit;
    };
    bool passed = !config_.direct.useAccelerometer ||
                  within(result.normalizedResidual[2], config_.maximumAccelerometerResidual);
    for (std::size_t i = 0; i < (coupled() ? 3u : 2u); ++i) {
        passed = passed && within(result.relativeStd[i], config_.maximumRelativeStd);
    }
    return passed;
}

inline void PeriodicPsoIdentifier::closeSegment() {
    collecting_ = false;
    const double t0 = current_.samples.front().time;
    const double t1 = current_.samples.back().time;
    if (t1 - t0 >= config_.minimumSegmentLength) {
        for (const auto& packet : lidar_) {
            if (packet.arrivalTime >= t0 && packet.arrivalTime <= t1) {
                current_.lidar.push_back(packet);
            }
        }
        segments_.push_back(std::move(current_));
        while (segments_.size() > config_.maximumSegments) {
            segments_.pop_front();
        }
        status_.pendingSeconds += t1 - t0;
        ++status_.collectedSegments;
        status_.collectedSeconds += t1 - t0;
    }
    current_ = Segment{};
    status_.storedSegments = segments_.size();
}

inline void PeriodicPsoIdentifier::addSample(const Sample& sample) {
    const bool finite = std::isfinite(sample.time) && std::isfinite(sample.steering) &&
                        std::isfinite(sample.yawRate) &&
                        std::isfinite(sample.lateralAcceleration) && std::isfinite(sample.speed);
    if (validationError_.empty() && (!finite || !(sample.time > lastSampleTime_))) {
        ++status_.rejectedSamples;
    } else if (validationError_.empty()) {
        lastSampleTime_ = sample.time;
        const double leadIn = config_.direct.leadIn;
        recent_.push_back(sample);
        while (recent_.front().time < sample.time - leadIn - 1.0) {
            recent_.pop_front();
        }
        const double keep = sample.time - config_.segmentLength - leadIn - 1.0;
        while (!lidar_.empty() && lidar_.front().arrivalTime < keep) {
            lidar_.pop_front();
        }
        if (collecting_) {
            const double last = current_.samples.back().time;
            const bool continuous = sample.speed >= config_.minimumSpeed && sample.time > last &&
                                    sample.time - last < 0.5;
            if (continuous) {
                current_.samples.push_back(sample);
            }
            if (!continuous || current_.samples.back().time - current_.samples.front().time >=
                                   config_.segmentLength) {
                closeSegment();
            }
        }
        if (!collecting_ && straightRecently()) {
            // A segment starts with the lead-in already held in recent_.
            current_ = Segment{};
            const double start = sample.time - leadIn;
            for (const auto& s : recent_) {
                if (s.time >= start - 1.0e-9) {
                    current_.samples.push_back(s);
                }
            }
            collecting_ = true;
        }
    }
}

inline void PeriodicPsoIdentifier::addLidar(const LidarPacket& packet) {
    const bool finite = std::isfinite(packet.arrivalTime) && std::isfinite(packet.articulation);
    if (validationError_.empty() && !finite) {
        ++status_.rejectedPackets;
    } else if (validationError_.empty() && coupled()) {
        lidar_.push_back(packet);
    }
}

inline std::optional<PeriodicPsoJob> PeriodicPsoIdentifier::takeJob() {
    std::optional<PeriodicPsoJob> job;
    if (validationError_.empty() && status_.pendingSeconds >= config_.batchPeriod &&
        segments_.size() >= config_.minimumSegments) {
        job.emplace();
        job->generation = status_.generation;
        job->sequence = ++jobsTaken_;
        job->configuration = configuration_;
        job->vehicle = vehicle_;
        job->loads = loads_;
        job->direct = config_.direct;
        job->segments.assign(segments_.begin(), segments_.end());
        status_.pendingSeconds = 0.0;
    }
    return job;
}

inline PeriodicPsoOutcome PeriodicPsoIdentifier::runJob(const PeriodicPsoJob& job) {
    const auto clock = std::chrono::steady_clock::now();
    PeriodicPsoOutcome outcome;
    outcome.generation = job.generation;
    outcome.sequence = job.sequence;
    outcome.configuration = job.configuration;
    outcome.loads = job.loads;
    const CorneringStiffnessIdentifier identifier(job.vehicle, job.configuration, job.direct);
    outcome.result = identifier.identify(job.segments);
    outcome.computeSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - clock).count();
    return outcome;
}

inline void PeriodicPsoIdentifier::handBack(const PeriodicPsoOutcome& outcome) {
    if (validationError_.empty()) {
        status_.lastBatchComputeSeconds = outcome.computeSeconds;
        status_.batchComputeSeconds += outcome.computeSeconds;
        if (outcome.generation != status_.generation || outcome.sequence <= newestHandedBack_) {
            ++status_.discardedBatches;
        } else if (!outcome.result.ok) {
            // No admissible stiffness or unusable data: keep the published value.
            newestHandedBack_ = outcome.sequence;
            status_.lastFailure = outcome.result.message;
            ++status_.failedBatches;
        } else if (!passesGates(outcome.result)) {
            // Biased (road bank) or poorly determined: keep the published value.
            newestHandedBack_ = outcome.sequence;
            status_.lastResult = outcome.result;
            ++status_.gatedBatches;
        } else {
            newestHandedBack_ = outcome.sequence;
            status_.lastResult = outcome.result;
            Stiffness stiffness = outcome.result.stiffness;
            if (!coupled()) {
                stiffness.semitrailer = 0.0;
            }
            const auto relative = [](double a, double b) { return std::abs(a - b) / b; };
            const bool moved =
                coupled() && outcome.loads != loads_ &&
                !(std::max({relative(loads_[0], outcome.loads[0]),
                            relative(loads_[1], outcome.loads[1]),
                            relative(loads_[2], outcome.loads[2])}) < config_.loadChangeThreshold);
            status_.stiffness = moved ? carried(stiffness, outcome.loads, loads_) : stiffness;
            status_.fromBatch = true;
            ++status_.batches;
            remembered_[coupled() ? 1 : 0] = {true, loads_, status_.stiffness};
            announce_ = true;
        }
    }
}

inline std::optional<PeriodicPsoUpdate> PeriodicPsoIdentifier::publish(double time) {
    std::optional<PeriodicPsoUpdate> update;
    if (validationError_.empty() && announce_) {
        announce_ = false;
        update = PeriodicPsoUpdate{time, configuration_, status_.stiffness, status_.fromBatch};
    }
    return update;
}

inline std::optional<PeriodicPsoUpdate> PeriodicPsoIdentifier::poll(double time) {
    const auto job = takeJob();
    if (job) {
        handBack(runJob(*job));
    }
    return publish(time);
}

}  // namespace csi
