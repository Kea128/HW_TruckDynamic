#pragma once

#include "truck_model/online_stiffness_identifier.hpp"
#include "truck_model/stiffness_direct_calibration.hpp"
#include "truck_model/tractor_direct_calibration.hpp"

#include <deque>
#include <optional>
#include <string>

// The direct scheme run online as a periodic batch (docs/5, section 9.10).
// The incoming record is cut into segments that start with steady straight
// running, detected from the measured signals; once `batchPeriod` seconds of
// new segments have been collected in the current configuration, the direct
// scheme (with the semitrailer calibrateCorneringStiffnessDirect, alone
// calibrateTractorStiffnessDirect) runs on the newest ones and its result is
// published as is if it passes the result gates. No road bank, no prior in
// the criterion. Before the first published batch of a configuration the
// start value is the last published batch in that configuration carried to
// the current loads (S40a), or the tyre-data prior.
namespace truck_model {

struct PeriodicDirectConfig {
    DirectCalibrationConfig direct{};
    // Straight running over the last direct.leadIn seconds: standard
    // deviations of the steering, yaw rate and accelerometer (about 2.5 times
    // the sensor noise, so that noise alone passes), and the mean yaw rate
    // within straightYawRateLevel of yawRateReference (a standstill gyro bias).
    double straightSteeringStd{0.1 * 0.017453292519943295};   // [rad]
    double straightYawRateStd{0.25 * 0.017453292519943295};   // [rad/s]
    double straightAccelerationStd{0.12};                      // [m/s^2]
    double straightYawRateLevel{0.2 * 0.017453292519943295};  // [rad/s]
    double yawRateReference{0.0};                                 // [rad/s]
    double minimumSpeed{5.0};            // segment samples [m/s]
    double segmentLength{60.0};          // including the lead-in [s]
    double minimumSegmentLength{10.0};   // shorter segments are dropped [s]
    double batchPeriod{120.0};           // new segment time between batches [s]
    std::size_t minimumSegments{3};
    std::size_t maximumSegments{20};     // newest used per batch
    StiffnessPriorConfig prior{};        // start values and load transfer
    // Payload from the total-mass estimate as in the online identifier
    // (S40b); a change of m2 by this fraction discards the segments.
    double loadChangeThreshold{0.05};
    double payloadResetThreshold{0.2};
    double minimumSemitrailerMass{2000.0};
    double maximumSemitrailerMass{50000.0};
    // Result gates: a batch is published only if its accelerometer normalized
    // residual is at most maximumAccelerometerResidual (when the accelerometer
    // is used; a road bank or another unmodelled lateral force raises it well
    // above 1) and the Gauss-Newton relative 1 sigma of every identified
    // stiffness (C1f, C1r, and C2r with the semitrailer) is at most
    // maximumRelativeStd (NaN fails). +infinity disables a gate.
    double maximumAccelerometerResidual{1.2};
    double maximumRelativeStd{0.013};

    [[nodiscard]] std::string validationError() const;
};

struct PeriodicDirectUpdate {
    double time{};
    VehicleConfiguration configuration{};
    CorneringStiffness stiffness{};  // semitrailer zero alone
    bool fromBatch{};                // false: start value
};

struct PeriodicDirectStatus {
    VehicleConfiguration configuration{};
    double semitrailerMass{};        // applied m2 [kg]
    CorneringStiffness stiffness{};  // published
    bool fromBatch{};
    std::size_t storedSegments{};
    double pendingSeconds{};         // new segment time since the last batch [s]
    // Since the last coupling change: segments kept and their time [s].
    std::size_t collectedSegments{};
    double collectedSeconds{};
    std::size_t batches{};           // results published
    std::size_t failedBatches{};     // no result: the published value was kept
    std::size_t gatedBatches{};      // result failed a gate: not published
    double batchComputeSeconds{};    // wall time of all batches [s]
    double lastBatchComputeSeconds{};
    DirectCalibrationResult lastResult{};  // of the last batch with a result, published or gated
};

class PeriodicDirectIdentifier {
public:
    PeriodicDirectIdentifier(
        const Parameters& vehicle,
        VehicleConfiguration configuration,
        PeriodicDirectConfig config = {});

    // A change discards the segments and restarts from the start value.
    void setConfiguration(VehicleConfiguration configuration);
    // As OnlineStiffnessIdentifier::setTotalMass.
    void setTotalMass(double totalMass);

    void addSample(const LateralSample& sample);
    // Ignored while the tractor runs alone.
    void addLidar(const LidarPacket& packet);

    // Publishes the start value once, then a batch result whenever a batch is
    // due and its result passes the gates; the batch runs synchronously
    // inside this call. A gated result is neither published nor remembered.
    std::optional<PeriodicDirectUpdate> poll(double time);

    [[nodiscard]] const PeriodicDirectStatus& status() const noexcept;
    // Current vehicle with the published stiffness; m2, iz2, c2r zero alone.
    [[nodiscard]] Parameters parameters() const;

private:
    struct Remembered {
        bool valid{};
        AxleLoads loads{};
        CorneringStiffness stiffness{};
    };

    [[nodiscard]] bool coupled() const noexcept;
    [[nodiscard]] AxleLoads loadsOf(const Parameters& vehicle) const;
    [[nodiscard]] bool passesGates(const DirectCalibrationResult& result) const;
    [[nodiscard]] bool straightRecently() const;
    void closeSegment();
    void restart();

    PeriodicDirectConfig config_{};
    Parameters nominal_{};
    Parameters vehicle_{};
    AxleLoads loads_{};
    VehicleConfiguration configuration_{};
    // Last batch result per configuration: [tractorOnly, semitrailer].
    Remembered remembered_[2]{};
    std::deque<LateralSample> recent_;
    std::deque<LidarPacket> lidar_;
    bool collecting_{};
    IdentificationSegment current_;
    std::deque<IdentificationSegment> segments_;
    PeriodicDirectStatus status_{};
    // A mass estimate has been applied since the last coupling change.
    bool massApplied_{};
    bool announce_{true};
};

}  // namespace truck_model
