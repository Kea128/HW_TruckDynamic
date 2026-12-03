#include "truck_model/stiffness_model.hpp"

#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace truck_model {
namespace {

void requirePositive(double value, const char* name) {
    if (!(value > 0.0) || !std::isfinite(value)) {
        std::ostringstream message;
        message << name << " must be finite and > 0";
        throw std::invalid_argument(message.str());
    }
}

// Rows K1, K2, l; columns D1f, D1r, D2r. (S12)
constexpr Matrix<3, 3> kCoordinatesFromSlip{{
    {1.0, -1.0, 0.0},
    {0.0, 1.0, -1.0},
    {0.0, 1.0, 0.0},
}};

}  // namespace

AxleLoads staticAxleLoads(const Parameters& p) {
    requirePositive(p.m1, "m1");
    requirePositive(p.m2, "m2");
    requirePositive(p.a1, "a1");
    requirePositive(p.b1, "b1");
    requirePositive(p.a2, "a2");
    requirePositive(p.b2, "b2");
    if (p.d1 < 0.0 || !std::isfinite(p.d1)) {
        throw std::invalid_argument("d1 must be finite and >= 0");
    }
    const double tractorWheelbase = p.a1 + p.b1;
    const double semitrailerWheelbase = p.a2 + p.b2;
    const double kingpin = p.m2 * kStiffnessGravity * p.b2 / semitrailerWheelbase;

    AxleLoads loads;
    loads.tractorFront = p.m1 * kStiffnessGravity * p.b1 / tractorWheelbase +
                       kingpin * (p.b1 - p.d1) / tractorWheelbase;
    loads.tractorRear = p.m1 * kStiffnessGravity * p.a1 / tractorWheelbase +
                      kingpin * (p.a1 + p.d1) / tractorWheelbase;
    loads.semitrailer = p.m2 * kStiffnessGravity * p.a2 / semitrailerWheelbase;
    requirePositive(loads.tractorFront, "static tractor front axle load");
    requirePositive(loads.tractorRear, "static tractor rear axle load");
    requirePositive(loads.semitrailer, "static semitrailer axle load");
    return loads;
}

AxleLoads tractorOnlyAxleLoads(const Parameters& p) {
    requirePositive(p.m1, "m1");
    requirePositive(p.a1, "a1");
    requirePositive(p.b1, "b1");
    const double tractorWheelbase = p.a1 + p.b1;
    AxleLoads loads;
    loads.tractorFront = p.m1 * kStiffnessGravity * p.b1 / tractorWheelbase;
    loads.tractorRear = p.m1 * kStiffnessGravity * p.a1 / tractorWheelbase;
    return loads;
}

CorneringStiffness stiffnessOf(const Parameters& p) {
    return {p.c1f, p.c1r, p.c2r};
}

Parameters withStiffness(Parameters p, const CorneringStiffness& stiffness) {
    p.c1f = stiffness.tractorFront;
    p.c1r = stiffness.tractorRear;
    p.c2r = stiffness.semitrailer;
    return p;
}

Vector<3> slipPerLateralAcceleration(
    const AxleLoads& loads,
    const CorneringStiffness& stiffness) {
    requirePositive(stiffness.tractorFront, "C1f");
    requirePositive(stiffness.tractorRear, "C1r");
    requirePositive(stiffness.semitrailer, "C2r");
    return {
        loads.tractorFront / (kStiffnessGravity * stiffness.tractorFront),
        loads.tractorRear / (kStiffnessGravity * stiffness.tractorRear),
        loads.semitrailer / (kStiffnessGravity * stiffness.semitrailer)};
}

StiffnessCoordinates coordinatesFromStiffness(
    const AxleLoads& loads,
    const CorneringStiffness& stiffness) {
    const auto slip = slipPerLateralAcceleration(loads, stiffness);
    const auto theta = multiply(kCoordinatesFromSlip, slip);
    return {theta[0], theta[1], theta[2]};
}

bool coordinatesAdmissible(const StiffnessCoordinates& c) {
    const double front = c.understeerGradient + c.slipLevel;
    const double rear = c.slipLevel;
    const double semitrailer = c.slipLevel - c.articulationGradient;
    return front > 0.0 && rear > 0.0 && semitrailer > 0.0 &&
           std::isfinite(front) && std::isfinite(semitrailer);
}

CorneringStiffness stiffnessFromCoordinates(
    const AxleLoads& loads,
    const StiffnessCoordinates& c) {
    if (!coordinatesAdmissible(c)) {
        throw std::invalid_argument(
            "stiffness coordinates imply a non-positive slip per lateral "
            "acceleration");
    }
    const double front = c.understeerGradient + c.slipLevel;
    const double rear = c.slipLevel;
    const double semitrailer = c.slipLevel - c.articulationGradient;
    return {
        loads.tractorFront / (kStiffnessGravity * front),
        loads.tractorRear / (kStiffnessGravity * rear),
        loads.semitrailer / (kStiffnessGravity * semitrailer)};
}

Matrix<3, 3> stiffnessJacobian(
    const AxleLoads& loads,
    const StiffnessCoordinates& c) {
    const auto stiffness = stiffnessFromCoordinates(loads, c);
    const double front = c.understeerGradient + c.slipLevel;
    const double rear = c.slipLevel;
    const double semitrailer = c.slipLevel - c.articulationGradient;
    // dC_i/dD_i = -C_i / D_i, and dD/d(K1, K2, l) has rows
    // D1f: [1, 0, 1], D1r: [0, 0, 1], D2r: [0, -1, 1].
    const double gFront = -stiffness.tractorFront / front;
    const double gRear = -stiffness.tractorRear / rear;
    const double gSemitrailer = -stiffness.semitrailer / semitrailer;
    return {{
        {gFront, 0.0, gFront},
        {0.0, 0.0, gRear},
        {0.0, -gSemitrailer, gSemitrailer},
    }};
}

StiffnessCoordinates steadyStateCoordinates(const Parameters& p) {
    return coordinatesFromStiffness(staticAxleLoads(p), stiffnessOf(p));
}

EquivalentWheelbases equivalentWheelbases(const Parameters& p) {
    requirePositive(p.c1f, "C1f");
    requirePositive(p.c1r, "C1r");
    requirePositive(p.c2r, "C2r");
    const double tractorWheelbase = p.a1 + p.b1;
    const double semitrailerWheelbase = p.a2 + p.b2;
    const double offset = p.b1 - p.d1;
    const double tractorGroup = p.c1r * p.tractorRearGroupRadius * p.tractorRearGroupRadius;
    const double semitrailerGroup = p.c2r * p.semitrailerGroupRadius * p.semitrailerGroupRadius;
    // (S13c): the group moments add curvature-proportional parts to the
    // steady axle forces, F_i = (W_i / g) ay + c_i r / U.
    const double frontExtra =
        (offset * semitrailerGroup / semitrailerWheelbase + tractorGroup) / tractorWheelbase;
    const double rearExtra =
        ((p.a1 + p.d1) * semitrailerGroup / semitrailerWheelbase - tractorGroup) / tractorWheelbase;
    const double semitrailerExtra = -semitrailerGroup / semitrailerWheelbase;
    EquivalentWheelbases result;
    result.tractor = tractorWheelbase + frontExtra / p.c1f - rearExtra / p.c1r;
    result.articulation =
        semitrailerWheelbase - offset + rearExtra / p.c1r - semitrailerExtra / p.c2r;
    return result;
}

double tractorOnlyEquivalentWheelbase(const Parameters& p) {
    requirePositive(p.c1f, "C1f");
    requirePositive(p.c1r, "C1r");
    const double tractorWheelbase = p.a1 + p.b1;
    const double tractorGroup = p.c1r * p.tractorRearGroupRadius * p.tractorRearGroupRadius;
    return tractorWheelbase + tractorGroup * (1.0 / p.c1f + 1.0 / p.c1r) / tractorWheelbase;
}

double criticalSpeed(const Parameters& p) {
    const auto c = steadyStateCoordinates(p);
    if (c.understeerGradient >= 0.0) {
        return std::numeric_limits<double>::infinity();
    }
    return std::sqrt(-equivalentWheelbases(p).tractor / c.understeerGradient);
}

std::string StiffnessPriorConfig::validationError() const {
    std::ostringstream errors;
    const auto checkAxle = [&errors](const TyreAxleSpec& spec, const char* name) {
        if (spec.tyres <= 0) {
            errors << name << ".tyres must be > 0; ";
        }
        if (!(spec.nominalTyreLoad > 0.0) || !std::isfinite(spec.nominalTyreLoad)) {
            errors << name << ".nominalTyreLoad must be finite and > 0; ";
        }
        if (!(spec.corneringCoefficient > 0.0) ||
            !std::isfinite(spec.corneringCoefficient)) {
            errors << name << ".corneringCoefficient must be finite and > 0; ";
        }
        if (!std::isfinite(spec.loadSensitivity)) {
            errors << name << ".loadSensitivity must be finite; ";
        }
    };
    checkAxle(tractorFront, "tractorFront");
    checkAxle(tractorRear, "tractorRear");
    checkAxle(semitrailer, "semitrailer");
    if (!(steering.totalTrail >= 0.0) || !std::isfinite(steering.totalTrail)) {
        errors << "steering.totalTrail must be finite and >= 0; ";
    }
    if (!std::isfinite(steering.steeringStiffness)) {
        errors << "steering.steeringStiffness must be finite; ";
    }
    if (!(relativeStd > 0.0) || !std::isfinite(relativeStd)) {
        errors << "relativeStd must be finite and > 0; ";
    }
    return errors.str();
}

double tyreCorneringStiffness(const TyreAxleSpec& spec, double tyreLoad) {
    const double ratio = tyreLoad / spec.nominalTyreLoad;
    const double coefficient =
        spec.corneringCoefficient * (1.0 + spec.loadSensitivity * (ratio - 1.0));
    if (!(coefficient > 0.0)) {
        throw std::invalid_argument(
            "load sensitivity drives the cornering coefficient non-positive");
    }
    return coefficient * tyreLoad;
}

double axleCorneringStiffness(const TyreAxleSpec& spec, double axleLoad) {
    requirePositive(axleLoad, "axle load");
    const double tyres = static_cast<double>(spec.tyres);
    return tyres * tyreCorneringStiffness(spec, axleLoad / tyres);
}

double compliantFrontStiffness(
    double tyreStiffness,
    const SteeringComplianceSpec& steering) {
    if (!(steering.steeringStiffness > 0.0)) {
        return tyreStiffness;
    }
    return tyreStiffness /
           (1.0 + tyreStiffness * steering.totalTrail / steering.steeringStiffness);
}

StiffnessPrior buildStiffnessPrior(
    const Parameters& parameters,
    const StiffnessPriorConfig& config) {
    const auto error = config.validationError();
    if (!error.empty()) {
        throw std::invalid_argument(error);
    }
    StiffnessPrior prior;
    prior.loads = staticAxleLoads(parameters);
    prior.stiffness.tractorFront = compliantFrontStiffness(
        axleCorneringStiffness(config.tractorFront, prior.loads.tractorFront),
        config.steering);
    prior.stiffness.tractorRear =
        axleCorneringStiffness(config.tractorRear, prior.loads.tractorRear);
    prior.stiffness.semitrailer =
        axleCorneringStiffness(config.semitrailer, prior.loads.semitrailer);
    prior.coordinates = coordinatesFromStiffness(prior.loads, prior.stiffness);

    // Var(ln C_i) = s^2 and dD_i/d(ln C_i) = -D_i, so Cov(D) = diag(D_i^2 s^2);
    // then Cov(theta) = T Cov(D) T^T with T = kCoordinatesFromSlip.
    const auto slip = slipPerLateralAcceleration(prior.loads, prior.stiffness);
    const double variance = config.relativeStd * config.relativeStd;
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
            double sum = 0.0;
            for (std::size_t k = 0; k < 3; ++k) {
                sum += kCoordinatesFromSlip[row][k] *
                       kCoordinatesFromSlip[column][k] * slip[k] * slip[k] *
                       variance;
            }
            prior.coordinateCovariance[row][column] = sum;
        }
    }
    return prior;
}

StiffnessPrior buildTractorOnlyPrior(
    const Parameters& parameters,
    const StiffnessPriorConfig& config) {
    const auto error = config.validationError();
    if (!error.empty()) {
        throw std::invalid_argument(error);
    }
    StiffnessPrior prior;
    prior.loads = tractorOnlyAxleLoads(parameters);
    prior.stiffness.tractorFront = compliantFrontStiffness(
        axleCorneringStiffness(config.tractorFront, prior.loads.tractorFront),
        config.steering);
    prior.stiffness.tractorRear =
        axleCorneringStiffness(config.tractorRear, prior.loads.tractorRear);
    const double front =
        prior.loads.tractorFront / (kStiffnessGravity * prior.stiffness.tractorFront);
    const double rear =
        prior.loads.tractorRear / (kStiffnessGravity * prior.stiffness.tractorRear);
    prior.coordinates = {front - rear, 0.0, rear};
    // (K1, l) = (D1f - D1r, D1r) with Cov(D) = diag(D_i^2 s^2).
    const double variance = config.relativeStd * config.relativeStd;
    prior.coordinateCovariance[0][0] = (front * front + rear * rear) * variance;
    prior.coordinateCovariance[0][2] = -rear * rear * variance;
    prior.coordinateCovariance[2][0] = -rear * rear * variance;
    prior.coordinateCovariance[2][2] = rear * rear * variance;
    return prior;
}

Vector<3> priorSlipPerLateralAcceleration(
    const AxleLoads& loads,
    const StiffnessPriorConfig& config) {
    const auto error = config.validationError();
    if (!error.empty()) {
        throw std::invalid_argument(error);
    }
    Vector<3> slip{};
    slip[0] = loads.tractorFront /
              (kStiffnessGravity *
               compliantFrontStiffness(
                   axleCorneringStiffness(config.tractorFront, loads.tractorFront),
                   config.steering));
    slip[1] = loads.tractorRear /
              (kStiffnessGravity * axleCorneringStiffness(config.tractorRear, loads.tractorRear));
    if (loads.semitrailer > 0.0) {
        slip[2] = loads.semitrailer /
                  (kStiffnessGravity *
                   axleCorneringStiffness(config.semitrailer, loads.semitrailer));
    }
    return slip;
}

}  // namespace truck_model
