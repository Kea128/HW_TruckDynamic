#pragma once

#include "sensor_model.hpp"

#include "truck_model/online_stiffness_identifier.hpp"
#include "truck_model/periodic_direct_identifier.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

// Online identification across coupling changes (docs/5, section 9.9): one
// tractor that runs alone and with semitrailers of different payloads on
// highway drives, a total-mass estimate as a longitudinal estimator would
// give it, and the OnlineStiffnessIdentifier fed with all of it in sequence.
namespace stiffness_study {

struct SwitchingPhase {
    std::string name;
    double semitrailerMass{};  // 0: tractor alone [kg]
    double duration{};         // highway drive [s]
    std::uint64_t seed{};      // sensors; the drive uses seed + 7
};

struct SwitchingPoint {
    std::array<double, 3> error{};  // C1f, C1r, C2r against this phase's truth [%]
    double lateral{};               // 2 s prediction on held-out runs [m]
    double articulation{};          // [deg]
};

// One batch of the periodic direct scheme that ran to a result.
struct SwitchingBatch {
    double time{};           // since the coupling change [s]
    std::size_t segments{};  // used by the batch
    // Of the batch result: yaw rate, lidar (0 alone), accelerometer.
    std::array<double, 3> normalizedResidual{};
    std::array<double, 3> relativeStd{};  // of ln C1f, ln C1r, ln C2r (NaN alone)
    double accelerometerScale{};
    double accelerometerBias{};  // [m/s^2]
    // C / W at the axle loads of the batch, NaN for C2r alone. [1/rad]
    std::array<double, 3> coefficient{};
    bool passed{};          // passed the result gates, i.e. was published
    SwitchingPoint result;  // errors and 2 s prediction of the batch result
};

struct SwitchingPhaseResult {
    std::string name;
    bool coupled{};
    double start{};  // identifier clock at the coupling change [s]
    SwitchingPoint early;  // 60 s after the coupling change
    SwitchingPoint end;
    double floorLateral{};       // true stiffnesses [m]
    double floorArticulation{};  // [deg]
    double appliedMass{};        // m2 at the end [kg]
    // Within this phase.
    std::size_t payloadChanges{};
    std::size_t windowSolves{};
    std::size_t windowAccepted{};
    // First data-based publication after the coupling change: an identifier
    // update that used the regression or a window, a published batch. [s]
    // NaN without one.
    double firstData{};
    double computeSeconds{};  // wall time of the scheme's calls [s]
    // Periodic direct scheme and hybrid: first published batch after the
    // coupling change (the hybrid's handover) [s] (NaN without one), batches
    // published and gated, their wall time [s], and every batch with a result.
    double firstBatch{};
    std::size_t batches{};
    std::size_t gatedBatches{};
    double batchSeconds{};
    double longestBatchSeconds{};
    std::size_t collectedSegments{};
    double collectedSeconds{};
    std::vector<SwitchingBatch> batchResults;
};

struct SwitchingResult {
    std::vector<SwitchingPhaseResult> phases;
    // Control: the last phase alone, from the prior, with its exact mass.
    SwitchingPoint lastPhaseExactMass;
    // Published stiffness errors once per second; C2r is NaN alone.
    std::vector<double> time;
    std::vector<double> front;
    std::vector<double> rear;
    std::vector<double> semitrailer;
};

// The phases of section 9.9: alone 600 s, 18 t 1200 s, alone 600 s, 30 t
// 1200 s (a quarter of each when quick).
[[nodiscard]] std::vector<SwitchingPhase> defaultSwitchingPhases(bool quick);

// Total-mass estimate t seconds after a coupling: none before 30 s, then
// 15 % high, settling to 3 % high with a 60 s time constant, plus 1 %
// deterministic ripple. [kg]
[[nodiscard]] double totalMassEstimate(double trueTotalMass, double t);

// Runs the identifier through `phases` with a 60 s standstill between them;
// the semitrailer geometry is the study one, the tractor its tractor.
[[nodiscard]] SwitchingResult runSwitchingScenario(
    const std::vector<SwitchingPhase>& phases,
    const SensorConfig& production,
    const truck_model::OnlineIdentifierConfig& config);

// Section 9.10: the same phases, simulated once (flatRoad: road bank zeroed),
// fed to the online identifier, to the periodic direct scheme (with its
// result gates) and to the hybrid "PSO first" scheme with the same total-mass
// estimates. The hybrid publishes, within each phase, the updates of its own
// online identifier until the periodic scheme publishes a batch, then the
// periodic scheme's (csi::HybridOnlineIdentifier built from the library
// classes); its batches are those of the periodic scheme.
struct SwitchingComparison {
    SwitchingResult identifier;
    SwitchingResult periodic;
    SwitchingResult hybrid;
};

[[nodiscard]] SwitchingComparison runSwitchingComparison(
    const std::vector<SwitchingPhase>& phases,
    const SensorConfig& production,
    const truck_model::OnlineIdentifierConfig& identifierConfig,
    const truck_model::PeriodicDirectConfig& periodicConfig,
    bool flatRoad);

}  // namespace stiffness_study
