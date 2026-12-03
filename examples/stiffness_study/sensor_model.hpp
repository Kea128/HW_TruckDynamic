#pragma once

#include "manoeuvres.hpp"
#include "truth_vehicle.hpp"

#include "truck_model/stiffness_data.hpp"

#include <cstdint>
#include <vector>

// Turns a truth trajectory into what the vehicle actually reports (docs/5,
// section 10.4): 20 Hz IMU/steering/speed with noise, biases and body-roll
// contamination, and a 10 Hz lidar articulation scan delivered 100-400 ms
// late with only its arrival time.
namespace stiffness_study {

struct SensorConfig {
    double samplePeriod{0.05};
    double yawRateNoiseStd{0.1 * 0.017453292519943295};
    double yawRateBias{0.15 * 0.017453292519943295};
    double accelerationNoiseStd{0.05};
    double accelerationBias{0.04};
    // Body roll per unit specific force; the accelerometer then reads
    // (1 + g * rollGradient) times the specific force. [rad*s^2/m]
    double rollGradient{0.006};
    // IMU position ahead of the tractor CG. [m]
    double imuLeverArm{0.0};
    double steeringNoiseStd{0.02 * 0.017453292519943295};
    double steeringOffset{0.12 * 0.017453292519943295};
    double speedNoiseStd{0.02};
    double lidarPeriod{0.1};
    double lidarNoiseStd{0.5 * 0.017453292519943295};
    double lidarOffset{0.3 * 0.017453292519943295};
    double lidarDelayMinimum{0.1};
    double lidarDelayMaximum{0.4};
    std::uint64_t seed{1};
};

struct SimulatedRun {
    truck_model::IdentificationSegment segment;
    // Truth at the sample instants, same order as segment.samples.
    std::vector<TruthOutputs> truth;
    // True scan instants and articulation, same order as segment.lidar.
    std::vector<double> lidarScanTimes;
    std::vector<double> lidarTruth;
};

// Integrates the truth vehicle with RK4 at integrationStep (which must divide
// both sensor periods) and samples the sensors.
[[nodiscard]] SimulatedRun simulateRun(
    const TruthVehicle& vehicle,
    const ManoeuvreProfile& manoeuvre,
    const SensorConfig& sensors,
    double integrationStep = 0.002);

}  // namespace stiffness_study
