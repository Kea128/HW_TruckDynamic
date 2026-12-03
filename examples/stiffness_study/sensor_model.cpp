#include "sensor_model.hpp"

#include "truck_model/deterministic_random.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace stiffness_study {
namespace {

std::size_t stepsPer(double period, double step) {
    const double ratio = period / step;
    const auto rounded = static_cast<std::size_t>(std::llround(ratio));
    if (rounded == 0 || std::abs(ratio - static_cast<double>(rounded)) > 1.0e-6) {
        throw std::invalid_argument(
            "integration step must divide the sensor periods exactly");
    }
    return rounded;
}

}  // namespace

SimulatedRun simulateRun(
    const TruthVehicle& vehicle,
    const ManoeuvreProfile& manoeuvre,
    const SensorConfig& sensors,
    double integrationStep) {
    const std::size_t stepsPerSample = stepsPer(sensors.samplePeriod, integrationStep);
    const std::size_t stepsPerScan = stepsPer(sensors.lidarPeriod, integrationStep);
    const auto totalSteps = static_cast<std::size_t>(
        std::floor(manoeuvre.duration() / integrationStep + 1.0e-9));

    truck_model::DeterministicRandom random(sensors.seed);
    const auto scanPhase = static_cast<std::size_t>(
        random.uniform() * static_cast<double>(stepsPerScan));
    const double accelerometerScale =
        1.0 + truck_model::kStiffnessGravity * sensors.rollGradient;

    SimulatedRun run;
    run.segment.label = manoeuvre.name;
    const auto profile = manoeuvre.profile();
    TruthState state = vehicle.initialState();

    struct Scan {
        double scan{};
        double arrival{};
        double truth{};
        double measured{};
    };
    std::vector<Scan> scans;

    for (std::size_t i = 0; i <= totalSteps; ++i) {
        const double time = static_cast<double>(i) * integrationStep;
        if (i % stepsPerSample == 0) {
            const auto inputs = profile(time);
            const auto truth = vehicle.evaluate(state, time, inputs);
            const double imuForce =
                truth.specificForce + sensors.imuLeverArm * truth.tractorYawAcceleration;
            truck_model::LateralSample sample;
            sample.time = time;
            sample.steering = inputs.steering + sensors.steeringOffset +
                              sensors.steeringNoiseStd * random.normal();
            sample.tractorYawRate = state.tractorYawRate + sensors.yawRateBias +
                                  sensors.yawRateNoiseStd * random.normal();
            sample.speed = inputs.speed + sensors.speedNoiseStd * random.normal();
            sample.lateralAcceleration = accelerometerScale * imuForce +
                                         sensors.accelerationBias +
                                         sensors.accelerationNoiseStd * random.normal();
            run.segment.samples.push_back(sample);
            run.truth.push_back(truth);
        }
        if (!vehicle.tractorOnly() && i >= scanPhase && (i - scanPhase) % stepsPerScan == 0) {
            Scan scan;
            scan.scan = time;
            scan.arrival = time + random.uniform(
                                      sensors.lidarDelayMinimum,
                                      sensors.lidarDelayMaximum);
            scan.truth = state.articulation;
            scan.measured = state.articulation + sensors.lidarOffset +
                            sensors.lidarNoiseStd * random.normal();
            scans.push_back(scan);
        }
        if (i < totalSteps) {
            vehicle.step(state, time, integrationStep, profile);
        }
    }

    const double lastSample = run.segment.samples.back().time;
    std::stable_sort(scans.begin(), scans.end(), [](const Scan& a, const Scan& b) {
        return a.arrival < b.arrival;
    });
    for (const auto& scan : scans) {
        if (scan.arrival > lastSample) {
            continue;
        }
        run.segment.lidar.push_back({scan.arrival, scan.measured});
        run.lidarScanTimes.push_back(scan.scan);
        run.lidarTruth.push_back(scan.truth);
    }
    return run;
}

}  // namespace stiffness_study
