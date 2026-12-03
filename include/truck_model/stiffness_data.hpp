#pragma once

#include <string>
#include <vector>

// Sensor records shared by the stiffness estimators (docs/5, section 1.2).
// They carry exactly what the vehicle provides: no scan stamp for the lidar,
// no semitrailer yaw rate, no sideslip.
namespace truck_model {

// One control-rate record. All channels are raw sensor values, offsets and
// scale errors included; the estimators model them.
struct LateralSample {
    double time{};
    // Front-wheel angle signal, i.e. steering-wheel angle over the nominal
    // ratio. [rad]
    double steering{};
    // Tractor IMU yaw rate r1. [rad/s]
    double tractorYawRate{};
    // Longitudinal speed U. [m/s]
    double speed{};
    // Tractor IMU lateral specific force (accelerometer output, body y). Road
    // bank does not appear in it; body roll does. [m/s^2]
    double lateralAcceleration{};
};

// One lidar articulation scan as it reaches the estimator. Only the arrival
// instant is known; the scan instant is arrival minus an unknown 100-400 ms.
struct LidarPacket {
    double arrivalTime{};
    // phi = theta1 - theta2. [rad]
    double articulation{};
};

// A contiguous recording. Samples are uniformly spaced with strictly
// increasing time; lidar packets may come in any order.
struct IdentificationSegment {
    std::string label;
    std::vector<LateralSample> samples;
    std::vector<LidarPacket> lidar;
};

// Empty when the segment is usable: at least two samples, strictly increasing
// finite times, finite channels, speed > 0.
[[nodiscard]] std::string segmentValidationError(
    const IdentificationSegment& segment);

}  // namespace truck_model
