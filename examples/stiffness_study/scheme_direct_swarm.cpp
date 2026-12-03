#include "schemes.hpp"

#include <chrono>
#include <cmath>
#include <string>
#include <utility>

namespace stiffness_study::schemes {
namespace {

namespace tk = truck_model;

}  // namespace

tk::DirectCalibrationConfig directConfig(const Context& context) {
    tk::DirectCalibrationConfig config;
    config.yawRateNoiseStd = context.sensors.yawRateNoiseStd;
    config.accelerationNoiseStd = context.sensors.accelerationNoiseStd;
    config.lidarNoiseStd = context.sensors.lidarNoiseStd;
    config.lidarDelayJitterStd =
        (context.sensors.lidarDelayMaximum - context.sensors.lidarDelayMinimum) / std::sqrt(12.0);
    config.imuLeverArm = context.sensors.imuLeverArm;
    return config;
}

SchemeResult directSwarmScheme(const Context& context, const tk::DirectCalibrationConfig& config,
                               std::string id, std::string name,
                               tk::DirectCalibrationResult* full) {
    const auto clock = std::chrono::steady_clock::now();
    const auto calibration =
        tk::calibrateCorneringStiffnessDirect(context.vehicle, context.segments, config);
    auto result = finish(context, std::move(id), std::move(name), calibration.coordinates);
    result.lidarDelay = calibration.lidarDelay;
    result.evaluations = calibration.evaluations;
    result.seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - clock).count();
    result.note = "swarm iterations " + std::to_string(calibration.iterations) +
                  ", accel scale " + std::to_string(calibration.accelerometerScale);
    if (full != nullptr) {
        *full = calibration;
    }
    return result;
}

}  // namespace stiffness_study::schemes
