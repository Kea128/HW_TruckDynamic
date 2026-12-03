#pragma once

#include "manoeuvres.hpp"
#include "sensor_model.hpp"
#include "truth_vehicle.hpp"

#include "truck_model/stiffness_identification.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

// Data generation and scoring shared by the study tool and the scheme
// benchmark (docs/5, chapters 7 and 8).
namespace stiffness_study {

// Repo tractor; semitrailer of the given mass with a three-axle group at
// 1.31 m spacing. Its yaw inertia scales with the mass (uniform load).
[[nodiscard]] truck_model::Parameters studyGeometry(double semitrailerMass);

// Truth vehicle reduced to the (K27) structure: linear tyres without lag,
// no load transfer, no rolling resistance, one semitrailer axle. Only the
// exact planar kinematics remain, so every consistent estimator must
// recover its linearized stiffness. Use with semitrailerGroupRadius = 0.
[[nodiscard]] TruthVehicleConfig linearTruthVehicle(const truck_model::Parameters& geometry);

struct Dataset {
    std::vector<SimulatedRun> runs;
    std::vector<truck_model::IdentificationSegment> segments;
};

// Section 7.1: at each speed a quasi-steady staircase, a sine steer, a
// pseudo-random steer and a straight run. The sensor seed advances per run;
// profileSeed seeds the pseudo-random steering of the first speed.
[[nodiscard]] Dataset testTrackCampaign(
    const TruthVehicle& truth,
    SensorConfig sensors,
    const std::vector<double>& speeds,
    bool quick,
    std::uint64_t profileSeed = 31);

// Held-out runs at 12 and 18 m/s: double lane change, step steer and a
// pseudo-random steer with its own seed.
[[nodiscard]] Dataset validationCampaign(
    const TruthVehicle& truth,
    SensorConfig sensors,
    bool quick);

// Gyro bias from a 30 s standstill record, where the true yaw rate is zero.
[[nodiscard]] double standstillGyroBias(const SensorConfig& sensors);

struct HorizonErrors {
    std::vector<double> time;
    std::vector<double> lateral;       // [m]
    std::vector<double> articulation;  // [rad]
    std::vector<double> yawRate;       // [rad/s]
};

// Section 8.3: RMS error of (K27) open-loop predictions over `horizon`,
// started from the truth state every `stride` seconds and driven by the
// truth's kinematic steering. The lateral error is the tractor CG
// displacement in the frame of the starting pose. With m2 = 0 in
// `parameters` the tractor model of buildTractorModel predicts instead.
[[nodiscard]] HorizonErrors predictionErrors(
    const std::vector<SimulatedRun>& runs,
    const truck_model::Parameters& parameters,
    double horizon,
    double stride);

// Calibration settings of the study: sensor noise as specified, standstill
// gyro bias, lidar delay prior deliberately off the true 0.25 s mean.
[[nodiscard]] truck_model::CalibrationConfig studyCalibrationConfig(
    const SensorConfig& sensors,
    double gyroBias,
    const std::vector<std::size_t>& swarmSegments);

}  // namespace stiffness_study
