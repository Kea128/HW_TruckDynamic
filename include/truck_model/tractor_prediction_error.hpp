#pragma once

#include "truck_model/articulated_vehicle.hpp"
#include "truck_model/stiffness_data.hpp"
#include "truck_model/stiffness_identification.hpp"
#include "truck_model/stiffness_model.hpp"

#include <cstddef>
#include <vector>

// Window prediction-error criterion of the tractor running without a
// semitrailer (docs/5, section 9.4). The 2-state model of buildTractorModel,
// augmented with the lateral disturbance field and the steering, gyro and
// accelerometer offsets, runs as a Kalman filter over the recorded inputs;
// the cost is (B27) over the yaw-rate and accelerometer innovations. It is
// PredictionErrorProblem without the semitrailer states and the lidar rows:
// same configuration (its lidar, semitrailer and lidar-offset fields are not
// used), first-order hold, two residual slots per sample and the same
// evaluation record (offsets[3] is zero).
namespace truck_model {

class TractorPredictionErrorProblem {
public:
    TractorPredictionErrorProblem(
        Parameters vehicle,
        std::vector<IdentificationSegment> segments,
        PredictionErrorConfig config);

    // Uses understeerGradient and slipLevel, i.e. D1f and D1r at the loads of
    // tractorOnlyAxleLoads; articulationGradient is ignored.
    [[nodiscard]] PredictionErrorEvaluation evaluate(
        const StiffnessCoordinates& coordinates,
        bool keepResiduals = false) const;

    [[nodiscard]] const AxleLoads& loads() const noexcept;
    [[nodiscard]] std::size_t residualSlots() const noexcept;

private:
    Parameters vehicle_{};
    AxleLoads loads_{};
    PredictionErrorConfig config_{};
    std::vector<IdentificationSegment> segments_;
    std::size_t slots_{};
};

}  // namespace truck_model
