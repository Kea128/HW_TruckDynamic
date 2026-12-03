#pragma once

#include "truck_model/stiffness_direct_calibration.hpp"

#include <vector>

// The direct scheme of docs/5 chapter 6 for the tractor running without a
// semitrailer (section 9.10): a particle swarm searches ln C1f, ln C1r against
// the open-loop output error of (S37b) simulated from straight running over
// each segment; yaw-rate and accelerometer channels only, no lidar, no delay.
// Offsets from the lead-ins (steering, gyro), accelerometer scale and bias in
// closed form, Levenberg-Marquardt refinement and Gauss-Newton uncertainty as
// in calibrateCorneringStiffnessDirect. The lidar fields of the config are not
// used.
namespace truck_model {

class TractorOutputErrorProblem {
public:
    TractorOutputErrorProblem(const Parameters& vehicle,
                              std::vector<IdentificationSegment> segments,
                              const DirectCalibrationConfig& config);

    // Uses tractorFront and tractorRear. Channels [yaw rate, -, accelerometer]
    // in the record; the lidar channel stays empty.
    [[nodiscard]] OutputErrorEvaluation evaluate(
        const CorneringStiffness& stiffness,
        bool keepErrors = false) const;

    [[nodiscard]] const DirectOffsets& offsets() const noexcept;
    [[nodiscard]] const std::vector<DirectLeadIn>& leadIns() const noexcept;
    [[nodiscard]] const AxleLoads& loads() const noexcept;

private:
    struct Segment {
        std::vector<double> time;     // from the segment start [s]
        std::vector<double> speed;    // [m/s], floored at minimumSpeed
        std::vector<double> input;    // delta_m - delta0 [rad]
        std::vector<double> yawRate;  // r1_m - b_r (0 when fitted) [rad/s]
        std::vector<double> lateral;  // a_m [m/s^2]
    };

    Parameters vehicle_{};
    AxleLoads loads_{};
    DirectCalibrationConfig config_{};
    DirectOffsets offsets_{};
    bool fitYawRateBias_{};
    std::vector<DirectLeadIn> leadIns_;
    std::vector<Segment> segments_;
    std::size_t slots_{};
};

// Result fields as calibrateCorneringStiffnessDirect: semitrailer stiffness
// and lidar delay zero, coordinates (K1, 0, l), the semitrailer entries of
// relativeStd and of the covariance NaN.
[[nodiscard]] DirectCalibrationResult calibrateTractorStiffnessDirect(
    const Parameters& vehicle,
    const std::vector<IdentificationSegment>& segments,
    const DirectCalibrationConfig& config = {});

}  // namespace truck_model
