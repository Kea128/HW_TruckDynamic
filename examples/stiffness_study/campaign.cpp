#include "campaign.hpp"

#include "truck_model/deterministic_random.hpp"
#include "truck_model/linear_discretization.hpp"

#include <cmath>
#include <map>

namespace stiffness_study {
namespace {

constexpr double kDeg = 0.017453292519943295;

void add(Dataset& data, const TruthVehicle& truth, const ManoeuvreProfile& manoeuvre,
         SensorConfig& sensors) {
    data.runs.push_back(simulateRun(truth, manoeuvre, sensors));
    data.runs.back().segment.label = manoeuvre.name;
    data.segments.push_back(data.runs.back().segment);
    ++sensors.seed;
}

}  // namespace

truck_model::Parameters studyGeometry(double semitrailerMass) {
    truck_model::Parameters p;
    p.m1 = 8000.0;
    p.iz1 = 25000.0;
    p.a1 = 1.5;
    p.b1 = 2.5;
    p.c1f = 220000.0;
    p.c1r = 300000.0;
    p.m2 = semitrailerMass;
    p.iz2 = 140000.0 * semitrailerMass / 18000.0;
    p.a2 = 4.0;
    p.b2 = 3.0;
    p.c2r = 500000.0;
    p.d1 = p.b1;
    p.vx = 15.0;
    p.semitrailerGroupRadius = 1.31 * std::sqrt(2.0 / 3.0);
    return p;
}

TruthVehicleConfig linearTruthVehicle(const truck_model::Parameters& geometry) {
    auto config = defaultTruthVehicle(geometry);
    const auto linearize = [](TruthTyre& tyre) {
        tyre.relaxationLength = 0.0;
        tyre.peakFriction = 50.0;
        tyre.frictionLoadSensitivity = 0.0;
        tyre.curvatureFactor = 0.0;
    };
    linearize(config.tractorFront.tyre);
    for (auto& axle : config.tractorRear) {
        linearize(axle.tyre);
    }
    auto single = config.semitrailer[1];
    single.loadShare = 1.0;
    single.position = -geometry.b2;
    linearize(single.tyre);
    config.semitrailer = {single};
    config.tractorCgHeight = 0.0;
    config.semitrailerCgHeight = 0.0;
    config.semitrailerRollingResistance = 0.0;
    return config;
}

Dataset testTrackCampaign(const TruthVehicle& truth, SensorConfig sensors,
                          const std::vector<double>& speeds, bool quick,
                          std::uint64_t profileSeed) {
    Dataset data;
    for (const double speed : speeds) {
        add(data, truth,
            quasiSteadyStaircase(truth, speed, {0.5, 1.0, 1.5, 2.0}, quick ? 4.0 : 6.0, 3.0),
            sensors);
        add(data, truth, sineSteer(truth, speed, 1.5, 0.3, 4), sensors);
        add(data, truth,
            pseudoRandomSteer(truth, speed, 1.0, 0.05, 1.5, quick ? 45.0 : 90.0,
                              profileSeed++),
            sensors);
        add(data, truth, straightRun(speed, 15.0), sensors);
    }
    return data;
}

Dataset validationCampaign(const TruthVehicle& truth, SensorConfig sensors, bool quick) {
    Dataset data;
    for (const double speed : {12.0, 18.0}) {
        add(data, truth, doubleLaneChange(truth, speed, 1.5, 0.4), sensors);
        add(data, truth, stepSteer(truth, speed, 1.5, 0.4, 4.0), sensors);
        add(data, truth,
            pseudoRandomSteer(truth, speed, 1.0, 0.05, 1.5, quick ? 30.0 : 60.0, 77), sensors);
    }
    return data;
}

double standstillGyroBias(const SensorConfig& sensors) {
    truck_model::DeterministicRandom random(sensors.seed + 7919);
    const auto count = static_cast<std::size_t>(30.0 / sensors.samplePeriod);
    double sum = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        sum += sensors.yawRateBias + sensors.yawRateNoiseStd * random.normal();
    }
    return sum / static_cast<double>(count);
}

HorizonErrors predictionErrors(const std::vector<SimulatedRun>& runs,
                               const truck_model::Parameters& parameters, double horizon,
                               double stride) {
    HorizonErrors out;
    std::vector<double> lateral;
    std::vector<double> articulation;
    std::vector<double> yawRate;
    std::vector<double> counts;
    std::map<long, truck_model::DiscreteDynamicModel> cache;
    for (const auto& run : runs) {
        const auto& truth = run.truth;
        const double dt = truth[1].time - truth[0].time;
        const auto steps = static_cast<std::size_t>(std::llround(horizon / dt));
        const auto every = static_cast<std::size_t>(std::llround(stride / dt));
        if (lateral.empty()) {
            lateral.assign(steps + 1, 0.0);
            articulation.assign(steps + 1, 0.0);
            yawRate.assign(steps + 1, 0.0);
            counts.assign(steps + 1, 0.0);
            for (std::size_t k = 0; k <= steps; ++k) {
                out.time.push_back(static_cast<double>(k) * dt);
            }
        }
        for (std::size_t start = 0; start + steps < truth.size(); start += every) {
            const auto& origin = truth[start];
            const double speed = origin.inputs.speed;
            const long key = std::lround(speed * 10.0);
            auto it = cache.find(key);
            if (it == cache.end()) {
                auto p = parameters;
                p.vx = static_cast<double>(key) / 10.0;
                truck_model::DynamicLinearModel model;
                if (p.m2 > 0.0) {
                    model = truck_model::buildDynamicModel(p);
                } else {
                    // Tractor alone: its two states, r2 and phi frozen at zero.
                    const auto tractor = truck_model::buildTractorModel(p);
                    for (std::size_t i = 0; i < 2; ++i) {
                        model.a[i][0] = tractor.a[i][0];
                        model.a[i][1] = tractor.a[i][1];
                        model.b[i] = tractor.b[i];
                    }
                }
                it = cache.emplace(key, truck_model::discretizeZeroOrderHold(model, dt)).first;
            }
            const auto& zoh = it->second;
            truck_model::Vector<4> x{origin.state.lateralVelocity, origin.state.tractorYawRate,
                                     origin.state.semitrailerYawRate, origin.state.articulation};
            double heading = 0.0;
            double offset = 0.0;
            const double c0 = std::cos(origin.state.heading);
            const double s0 = std::sin(origin.state.heading);
            for (std::size_t k = 1; k <= steps; ++k) {
                const double input = 0.5 * (truth[start + k - 1].inputs.steering +
                                            truth[start + k].inputs.steering);
                const auto previous = x;
                auto next = truck_model::multiply(zoh.a, x);
                for (std::size_t i = 0; i < 4; ++i) {
                    next[i] += zoh.b[i] * input;
                }
                x = next;
                const double previousHeading = heading;
                heading += 0.5 * dt * (previous[1] + x[1]);
                offset += 0.5 * dt *
                          (speed * std::sin(previousHeading) +
                           previous[0] * std::cos(previousHeading) +
                           speed * std::sin(heading) + x[0] * std::cos(heading));
                const auto& actual = truth[start + k];
                const double dx = actual.state.x - origin.state.x;
                const double dy = actual.state.y - origin.state.y;
                const double actualOffset = -s0 * dx + c0 * dy;
                lateral[k] += std::pow(offset - actualOffset, 2);
                articulation[k] += std::pow(x[3] - actual.state.articulation, 2);
                yawRate[k] += std::pow(x[1] - actual.state.tractorYawRate, 2);
                counts[k] += 1.0;
            }
        }
    }
    for (std::size_t k = 0; k < lateral.size(); ++k) {
        const double n = std::max(counts[k], 1.0);
        out.lateral.push_back(std::sqrt(lateral[k] / n));
        out.articulation.push_back(std::sqrt(articulation[k] / n));
        out.yawRate.push_back(std::sqrt(yawRate[k] / n));
    }
    return out;
}

truck_model::CalibrationConfig studyCalibrationConfig(
    const SensorConfig& sensors, double gyroBias,
    const std::vector<std::size_t>& swarmSegments) {
    truck_model::CalibrationConfig config;
    config.gradient.yawRateBias = gyroBias;
    config.prediction.yawRateNoiseStd = sensors.yawRateNoiseStd;
    config.prediction.accelerationNoiseStd = sensors.accelerationNoiseStd;
    config.prediction.lidarNoiseStd = sensors.lidarNoiseStd;
    config.prediction.lidarDelayJitterStd =
        (sensors.lidarDelayMaximum - sensors.lidarDelayMinimum) / std::sqrt(12.0);
    config.prediction.yawRateBiasStd = 0.02 * kDeg;  // standstill calibration
    config.estimateLidarDelay = true;
    config.lidarDelay = 0.2;  // deliberately off the true 0.25 s mean
    config.lidarDelayPriorStd = 0.1;
    config.swarmSegments = swarmSegments;
    return config;
}

}  // namespace stiffness_study
