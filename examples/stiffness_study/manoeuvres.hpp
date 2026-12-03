#pragma once

#include "truth_vehicle.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

// Open-loop test-track manoeuvres (docs/5, section 7.1) and a mixed highway
// drive (section 9.9). Steering amplitudes are set from the linearized
// steady-state gain of the truth vehicle, so the quoted lateral accelerations
// are approximate.
namespace stiffness_study {

// Inputs tabulated on a uniform grid and linearly interpolated.
struct ManoeuvreProfile {
    std::string name;
    double step{0.01};
    std::vector<double> steering;  // kinematic road-wheel angle [rad]
    std::vector<double> speed;     // [m/s]
    std::vector<double> bank;      // [rad]

    [[nodiscard]] double duration() const;
    [[nodiscard]] TruthInputs at(double time) const;
    [[nodiscard]] TruthInputProfile profile() const;
};

// Left staircase through `levels` (lateral accelerations, m/s^2), back to zero,
// then the mirrored right staircase. Each level is held `hold` seconds after a
// raised-cosine transition of `transition` seconds.
[[nodiscard]] ManoeuvreProfile quasiSteadyStaircase(
    const TruthVehicle& vehicle,
    double speed,
    const std::vector<double>& levels,
    double hold,
    double transition);

// Sine steer with raised-cosine fade over the first and last half period.
[[nodiscard]] ManoeuvreProfile sineSteer(
    const TruthVehicle& vehicle,
    double speed,
    double peakLateralAcceleration,
    double frequency,
    int cycles);

// Sum of 40 log-spaced cosines with random phases, scaled to the requested
// lateral-acceleration RMS through the steady-state gain.
[[nodiscard]] ManoeuvreProfile pseudoRandomSteer(
    const TruthVehicle& vehicle,
    double speed,
    double rmsLateralAcceleration,
    double lowFrequency,
    double highFrequency,
    double duration,
    std::uint64_t seed);

// Ramp to the level in riseTime, hold, ramp back, hold; left then right.
[[nodiscard]] ManoeuvreProfile stepSteer(
    const TruthVehicle& vehicle,
    double speed,
    double lateralAcceleration,
    double riseTime,
    double hold);

// One sine period, a pause, the opposite sine period.
[[nodiscard]] ManoeuvreProfile doubleLaneChange(
    const TruthVehicle& vehicle,
    double speed,
    double peakLateralAcceleration,
    double frequency);

[[nodiscard]] ManoeuvreProfile straightRun(double speed, double duration);

// Highway-like drive: speed between 15 and 22 m/s, quasi-steady curves of
// random radius and side with clothoid-like transitions, superelevation in the
// curves, 2 % crossfall on the straights, lane keeping corrections and
// occasional lane changes.
[[nodiscard]] ManoeuvreProfile highwayDrive(
    const TruthVehicle& vehicle,
    double duration,
    std::uint64_t seed);

}  // namespace stiffness_study
