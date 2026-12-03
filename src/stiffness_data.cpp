#include "truck_model/stiffness_data.hpp"

#include <cmath>
#include <sstream>

namespace truck_model {

std::string segmentValidationError(const IdentificationSegment& segment) {
    std::ostringstream errors;
    if (segment.samples.size() < 2) {
        errors << "segment '" << segment.label << "' needs at least two samples; ";
        return errors.str();
    }
    for (std::size_t i = 0; i < segment.samples.size(); ++i) {
        const auto& s = segment.samples[i];
        if (!std::isfinite(s.time) || !std::isfinite(s.steering) ||
            !std::isfinite(s.tractorYawRate) || !std::isfinite(s.speed) ||
            !std::isfinite(s.lateralAcceleration)) {
            errors << "sample " << i << " is not finite; ";
            break;
        }
        if (!(s.speed > 0.0)) {
            errors << "sample " << i << " has speed <= 0; ";
            break;
        }
        if (i > 0 && !(s.time > segment.samples[i - 1].time)) {
            errors << "sample times must strictly increase at " << i << "; ";
            break;
        }
    }
    for (std::size_t i = 0; i < segment.lidar.size(); ++i) {
        const auto& packet = segment.lidar[i];
        if (!std::isfinite(packet.arrivalTime) ||
            !std::isfinite(packet.articulation)) {
            errors << "lidar packet " << i << " is not finite; ";
            break;
        }
    }
    return errors.str();
}

}  // namespace truck_model
