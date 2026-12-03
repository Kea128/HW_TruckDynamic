#include "manoeuvres.hpp"

#include "truck_model/deterministic_random.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace stiffness_study {
namespace {

constexpr double kStep = 0.01;
constexpr double kPi = 3.14159265358979323846;

// Raised-cosine blend from 0 at s <= 0 to 1 at s >= 1.
double blend(double s) {
    s = std::clamp(s, 0.0, 1.0);
    return 0.5 - 0.5 * std::cos(kPi * s);
}

std::size_t sampleCount(double duration) {
    return static_cast<std::size_t>(std::llround(duration / kStep));
}

// Appends steering segments at constant speed and zero bank.
class SteeringBuilder {
public:
    SteeringBuilder(std::string name, double speed) {
        profile_.name = std::move(name);
        profile_.step = kStep;
        speed_ = speed;
        push(0.0);
    }

    void hold(double duration) {
        for (std::size_t i = 0; i < sampleCount(duration); ++i) {
            push(last_);
        }
    }

    void transition(double target, double duration) {
        const double start = last_;
        const std::size_t count = std::max<std::size_t>(sampleCount(duration), 1);
        for (std::size_t i = 1; i <= count; ++i) {
            push(start + (target - start) *
                             blend(static_cast<double>(i) / static_cast<double>(count)));
        }
    }

    void push(double steering) {
        profile_.steering.push_back(steering);
        profile_.speed.push_back(speed_);
        profile_.bank.push_back(0.0);
        last_ = steering;
    }

    [[nodiscard]] ManoeuvreProfile finish() { return std::move(profile_); }

private:
    ManoeuvreProfile profile_;
    double speed_{};
    double last_{};
};

}  // namespace

double ManoeuvreProfile::duration() const {
    return steering.size() < 2 ? 0.0
                               : step * static_cast<double>(steering.size() - 1);
}

TruthInputs ManoeuvreProfile::at(double time) const {
    if (steering.empty()) {
        throw std::logic_error("empty manoeuvre profile");
    }
    TruthInputs inputs;
    if (steering.size() == 1) {
        inputs.steering = steering[0];
        inputs.speed = speed[0];
        inputs.bank = bank[0];
        return inputs;
    }
    const double last = static_cast<double>(steering.size() - 1);
    const double position = std::clamp(time / step, 0.0, last);
    const auto index = std::min(
        static_cast<std::size_t>(position), steering.size() - 2);
    const double weight = position - static_cast<double>(index);
    const auto lerp = [index, weight](const std::vector<double>& values) {
        return values[index] + weight * (values[index + 1] - values[index]);
    };
    inputs.steering = lerp(steering);
    inputs.speed = lerp(speed);
    inputs.bank = lerp(bank);
    inputs.acceleration = (speed[index + 1] - speed[index]) / step;
    return inputs;
}

TruthInputProfile ManoeuvreProfile::profile() const {
    auto shared = std::make_shared<const ManoeuvreProfile>(*this);
    return [shared](double time) { return shared->at(time); };
}

ManoeuvreProfile quasiSteadyStaircase(
    const TruthVehicle& vehicle,
    double speed,
    const std::vector<double>& levels,
    double hold,
    double transition) {
    const double gain = vehicle.lateralAccelerationGain(speed);
    SteeringBuilder builder("quasi-steady staircase", speed);
    builder.hold(3.0);
    for (const double side : {1.0, -1.0}) {
        for (const double level : levels) {
            builder.transition(side * level / gain, transition);
            builder.hold(hold);
        }
        builder.transition(0.0, transition);
        builder.hold(3.0);
    }
    return builder.finish();
}

ManoeuvreProfile sineSteer(
    const TruthVehicle& vehicle,
    double speed,
    double peakLateralAcceleration,
    double frequency,
    int cycles) {
    const double amplitude =
        peakLateralAcceleration / vehicle.lateralAccelerationGain(speed);
    const double period = 1.0 / frequency;
    const double active = static_cast<double>(cycles) * period;
    SteeringBuilder builder("sine steer", speed);
    builder.hold(2.0);
    for (std::size_t i = 1; i <= sampleCount(active); ++i) {
        const double t = static_cast<double>(i) * kStep;
        const double fade =
            std::min(blend(t / (0.5 * period)), blend((active - t) / (0.5 * period)));
        builder.push(amplitude * fade * std::sin(2.0 * kPi * frequency * t));
    }
    builder.transition(0.0, 0.2);
    builder.hold(3.0);
    return builder.finish();
}

ManoeuvreProfile pseudoRandomSteer(
    const TruthVehicle& vehicle,
    double speed,
    double rmsLateralAcceleration,
    double lowFrequency,
    double highFrequency,
    double duration,
    std::uint64_t seed) {
    constexpr int components = 40;
    truck_model::DeterministicRandom random(seed);
    std::vector<double> frequencies(components);
    std::vector<double> phases(components);
    for (int k = 0; k < components; ++k) {
        frequencies[k] =
            lowFrequency * std::pow(highFrequency / lowFrequency,
                                    static_cast<double>(k) / (components - 1));
        phases[k] = 2.0 * kPi * random.uniform();
    }
    const std::size_t count = sampleCount(duration);
    std::vector<double> raw(count);
    double sumSquares = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        const double t = static_cast<double>(i) * kStep;
        double value = 0.0;
        for (int k = 0; k < components; ++k) {
            value += std::cos(2.0 * kPi * frequencies[k] * t + phases[k]);
        }
        raw[i] = value;
        sumSquares += value * value;
    }
    const double rawRms = std::sqrt(sumSquares / static_cast<double>(count));
    const double scale = rmsLateralAcceleration /
                         vehicle.lateralAccelerationGain(speed) / rawRms;
    SteeringBuilder builder("pseudo-random steer", speed);
    builder.hold(2.0);
    for (std::size_t i = 0; i < count; ++i) {
        const double t = static_cast<double>(i) * kStep;
        const double fade = std::min(blend(t / 2.0), blend((duration - t) / 2.0));
        builder.push(scale * fade * raw[i]);
    }
    builder.transition(0.0, 0.2);
    builder.hold(2.0);
    return builder.finish();
}

ManoeuvreProfile stepSteer(
    const TruthVehicle& vehicle,
    double speed,
    double lateralAcceleration,
    double riseTime,
    double hold) {
    const double level = lateralAcceleration / vehicle.lateralAccelerationGain(speed);
    SteeringBuilder builder("step steer", speed);
    builder.hold(2.0);
    for (const double side : {1.0, -1.0}) {
        builder.transition(side * level, riseTime);
        builder.hold(hold);
        builder.transition(0.0, riseTime);
        builder.hold(hold);
    }
    return builder.finish();
}

ManoeuvreProfile doubleLaneChange(
    const TruthVehicle& vehicle,
    double speed,
    double peakLateralAcceleration,
    double frequency) {
    const double amplitude =
        peakLateralAcceleration / vehicle.lateralAccelerationGain(speed);
    const double period = 1.0 / frequency;
    SteeringBuilder builder("double lane change", speed);
    builder.hold(2.0);
    for (const double side : {1.0, -1.0}) {
        for (std::size_t i = 1; i <= sampleCount(period); ++i) {
            const double t = static_cast<double>(i) * kStep;
            builder.push(side * amplitude * std::sin(2.0 * kPi * frequency * t));
        }
        builder.hold(1.0);
    }
    builder.hold(3.0);
    return builder.finish();
}

ManoeuvreProfile straightRun(double speed, double duration) {
    SteeringBuilder builder("straight", speed);
    builder.hold(duration);
    return builder.finish();
}

ManoeuvreProfile highwayDrive(
    const TruthVehicle& vehicle,
    double duration,
    std::uint64_t seed) {
    truck_model::DeterministicRandom random(seed);
    const std::size_t total = sampleCount(duration) + 1;
    std::vector<double> lateral;
    std::vector<double> speed;
    std::vector<double> bank;
    lateral.reserve(total);
    speed.reserve(total);
    bank.reserve(total);

    double currentSpeed = 18.0;
    double targetSpeed = 18.0;
    double lastBank = 0.0;
    const auto push = [&](double ay, double roadBank) {
        const double change = std::clamp(
            targetSpeed - currentSpeed, -0.2 * kStep, 0.2 * kStep);
        currentSpeed += change;
        lateral.push_back(ay);
        speed.push_back(currentSpeed);
        bank.push_back(roadBank);
    };

    while (lateral.size() < total) {
        targetSpeed = random.uniform(15.0, 22.0);
        if (random.uniform() < 0.55) {
            const double side = random.uniform() < 0.5 ? 1.0 : -1.0;
            const double level = side * random.uniform(0.4, 1.8);
            // Superelevation slopes the road down toward the curve centre.
            const double superelevation = side * 0.04;
            const double entry = random.uniform(3.0, 5.0);
            const double holdTime = random.uniform(8.0, 20.0);
            const double exit = random.uniform(3.0, 5.0);
            const std::size_t entryCount = sampleCount(entry);
            for (std::size_t i = 0; i < entryCount && lateral.size() < total; ++i) {
                const double w =
                    blend(static_cast<double>(i) / static_cast<double>(entryCount));
                push(w * level, lastBank + w * (superelevation - lastBank));
            }
            for (std::size_t i = 0; i < sampleCount(holdTime) && lateral.size() < total;
                 ++i) {
                push(level, superelevation);
            }
            const std::size_t exitCount = sampleCount(exit);
            for (std::size_t i = 0; i < exitCount && lateral.size() < total; ++i) {
                const double w =
                    blend(static_cast<double>(i) / static_cast<double>(exitCount));
                push((1.0 - w) * level, (1.0 - w) * superelevation);
            }
            lastBank = 0.0;
        } else {
            // Crossfall drains to one side; a lane change may happen on it.
            const double crossfall = (random.uniform() < 0.5 ? 1.0 : -1.0) * 0.02;
            const double length = random.uniform(8.0, 20.0);
            const bool laneChange = random.uniform() < 0.4;
            const double changeStart = random.uniform(2.0, length - 6.0);
            const double changeSide = random.uniform() < 0.5 ? 1.0 : -1.0;
            const double startBank = lastBank;
            for (std::size_t i = 0; i < sampleCount(length) && lateral.size() < total;
                 ++i) {
                const double s = static_cast<double>(i) * kStep;
                double ay = 0.0;
                if (laneChange && s >= changeStart && s < changeStart + 4.0) {
                    ay = changeSide * 1.0 *
                         std::sin(2.0 * kPi * 0.25 * (s - changeStart));
                }
                push(ay, startBank + blend(s / 2.0) * (crossfall - startBank));
            }
            lastBank = crossfall;
        }
    }

    // Lane-keeping corrections: ten random-phase sinusoids between 0.05 and
    // 0.5 Hz, about 0.12 m/s^2 RMS of lateral acceleration.
    constexpr int components = 10;
    std::vector<double> frequencies(components);
    std::vector<double> phases(components);
    for (int k = 0; k < components; ++k) {
        frequencies[k] =
            0.05 * std::pow(10.0, static_cast<double>(k) / (components - 1));
        phases[k] = 2.0 * kPi * random.uniform();
    }
    const double correctionAmplitude = 0.12 * std::sqrt(2.0 / components);

    ManoeuvreProfile profile;
    profile.name = "highway drive";
    profile.step = kStep;
    profile.steering.resize(total);
    profile.speed = speed;
    profile.bank = bank;
    for (std::size_t i = 0; i < total; ++i) {
        const double t = static_cast<double>(i) * kStep;
        double correction = 0.0;
        for (int k = 0; k < components; ++k) {
            correction += std::cos(2.0 * kPi * frequencies[k] * t + phases[k]);
        }
        correction *= correctionAmplitude;
        profile.steering[i] =
            (lateral[i] + correction) / vehicle.lateralAccelerationGain(speed[i]);
    }
    return profile;
}

}  // namespace stiffness_study
