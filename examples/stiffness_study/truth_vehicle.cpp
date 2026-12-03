#include "truth_vehicle.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace stiffness_study {
namespace {

constexpr double kGravity = truck_model::kStiffnessGravity;
constexpr std::size_t kMaximumAxles = 16;
// Packed layout: x, y, heading, phi, v_y1, r1, r2, then one slip per axle.
constexpr std::size_t kSlipOffset = 7;

double corneringCoefficient(const TruthTyre& tyre, double load) {
    const double ratio = load / tyre.nominalLoad;
    return tyre.corneringCoefficient *
           (1.0 + tyre.corneringLoadSensitivity * (ratio - 1.0));
}

double tyreStiffness(const TruthTyre& tyre, double load) {
    return corneringCoefficient(tyre, load) * load;
}

// Magic-Formula shape with initial slope kappa(Fz) * Fz and peak mu(Fz) * Fz.
double tyreForce(const TruthTyre& tyre, double slip, double load) {
    if (!(load > 0.0)) {
        return 0.0;
    }
    const double ratio = load / tyre.nominalLoad;
    const double friction =
        tyre.peakFriction * (1.0 + tyre.frictionLoadSensitivity * (ratio - 1.0));
    const double peak = friction * load;
    const double stiffness = tyreStiffness(tyre, load);
    const double shape = tyre.shapeFactor;
    const double b = stiffness / (shape * peak);
    const double bx = b * slip;
    return peak * std::sin(shape * std::atan(
                               bx - tyre.curvatureFactor * (bx - std::atan(bx))));
}

// Whole-axle lateral force with quasi-static lateral load transfer: the axle's
// own force times (unit CG height / track) moves load to the outer side. The
// sum of the two sides is even in the transfer, so only its size matters.
double axleForce(
    const TruthAxle& axle,
    double slip,
    double axleLoad,
    double cgHeight) {
    const double perSide = static_cast<double>(axle.tyresPerSide);
    const double half = 0.5 * axleLoad;
    double force = 2.0 * perSide * tyreForce(axle.tyre, slip, half / perSide);
    if (!(cgHeight > 0.0)) {
        return force;
    }
    // The transfer changes the sum only at second order in its size, so two
    // fixed-point passes are converged to well below the tyre-model accuracy.
    for (int iteration = 0; iteration < 2; ++iteration) {
        const double transfer = cgHeight / axle.trackWidth * std::abs(force);
        const double inner = std::max(half - transfer, 0.0);
        const double outer = half + transfer;
        force = perSide * (tyreForce(axle.tyre, slip, inner / perSide) +
                           tyreForce(axle.tyre, slip, outer / perSide));
    }
    return force;
}

double axleStiffness(const TruthAxle& axle, double axleLoad) {
    const double tyres = 2.0 * static_cast<double>(axle.tyresPerSide);
    return tyres * tyreStiffness(axle.tyre, axleLoad / tyres);
}

void checkGroup(
    const std::vector<TruthAxle>& group,
    double expectedCentroid,
    const char* name) {
    if (group.empty()) {
        throw std::invalid_argument(std::string(name) + " needs at least one axle");
    }
    double share = 0.0;
    double centroid = 0.0;
    for (const auto& axle : group) {
        if (!(axle.loadShare > 0.0) || axle.tyresPerSide <= 0 ||
            !(axle.trackWidth > 0.0)) {
            throw std::invalid_argument(std::string(name) + " has an invalid axle");
        }
        share += axle.loadShare;
        centroid += axle.loadShare * axle.position;
    }
    if (std::abs(share - 1.0) > 1.0e-9) {
        throw std::invalid_argument(std::string(name) + " load shares must sum to 1");
    }
    if (std::abs(centroid - expectedCentroid) > 1.0e-9) {
        throw std::invalid_argument(
            std::string(name) + " load centroid must match the (K27) axle position");
    }
}

// Gaussian elimination with partial pivoting for the 3x3 lateral block.
std::array<double, 3> solve3(std::array<std::array<double, 3>, 3> m,
                             std::array<double, 3> rhs) {
    for (std::size_t column = 0; column < 3; ++column) {
        std::size_t pivot = column;
        for (std::size_t row = column + 1; row < 3; ++row) {
            if (std::abs(m[row][column]) > std::abs(m[pivot][column])) {
                pivot = row;
            }
        }
        std::swap(m[column], m[pivot]);
        std::swap(rhs[column], rhs[pivot]);
        for (std::size_t row = column + 1; row < 3; ++row) {
            const double factor = m[row][column] / m[column][column];
            for (std::size_t k = column; k < 3; ++k) {
                m[row][k] -= factor * m[column][k];
            }
            rhs[row] -= factor * rhs[column];
        }
    }
    std::array<double, 3> x{};
    for (std::size_t ii = 3; ii-- > 0;) {
        double value = rhs[ii];
        for (std::size_t k = ii + 1; k < 3; ++k) {
            value -= m[ii][k] * x[k];
        }
        x[ii] = value / m[ii][ii];
    }
    return x;
}

}  // namespace

TruthVehicleConfig defaultTruthVehicle(const truck_model::Parameters& geometry) {
    TruthVehicleConfig config;
    config.geometry = geometry;

    config.tractorFront.position = geometry.a1;
    config.tractorFront.tyresPerSide = 1;
    config.tractorFront.trackWidth = 2.05;
    config.tractorFront.tyre = {36000.0, 5.4, -0.30, 0.90, -0.10, 1.3, -0.5, 0.55};

    TruthAxle drive;
    drive.position = -geometry.b1;
    drive.tyresPerSide = 2;
    drive.trackWidth = 1.85;
    drive.loadShare = 1.0;
    drive.tyre = {33000.0, 5.2, -0.35, 0.85, -0.10, 1.3, -0.5, 0.60};
    config.tractorRear = {drive};

    constexpr double spacing = 1.31;
    TruthAxle semitrailerAxle;
    semitrailerAxle.tyresPerSide = 1;
    semitrailerAxle.trackWidth = 2.04;
    semitrailerAxle.loadShare = 1.0 / 3.0;
    semitrailerAxle.tyre = {44000.0, 5.9, -0.35, 0.85, -0.10, 1.3, -0.5, 0.65};
    config.semitrailer.clear();
    for (const double offset : {spacing, 0.0, -spacing}) {
        semitrailerAxle.position = -geometry.b2 + offset;
        config.semitrailer.push_back(semitrailerAxle);
    }
    config.tractorCgHeight = 1.1;
    config.semitrailerCgHeight = 1.7;
    config.steeringTotalTrail = 0.05;
    config.steeringStiffness = 5.0e4;
    config.semitrailerRollingResistance = 0.006;
    return config;
}

TruthVehicleConfig defaultTruthTractor(const truck_model::Parameters& geometry) {
    auto config = defaultTruthVehicle(geometry);
    config.semitrailer.clear();
    return config;
}

TruthVehicle::TruthVehicle(TruthVehicleConfig config)
    : config_(std::move(config)) {
    const auto& g = config_.geometry;
    if (!(g.iz1 > 0.0) || (!tractorOnly() && !(g.iz2 > 0.0))) {
        throw std::invalid_argument("truth vehicle inertias must be > 0");
    }
    loads_ = tractorOnly() ? truck_model::tractorOnlyAxleLoads(g)
                           : truck_model::staticAxleLoads(g);
    if (std::abs(config_.tractorFront.position - g.a1) > 1.0e-9) {
        throw std::invalid_argument("tractor front axle must sit at +a1");
    }
    checkGroup(config_.tractorRear, -g.b1, "tractorRear");
    if (!tractorOnly()) {
        checkGroup(config_.semitrailer, -g.b2, "semitrailer");
    }
    if (axleCount() > kMaximumAxles) {
        throw std::invalid_argument("too many axles for the truth vehicle");
    }
    axleLoads_.push_back(loads_.tractorFront);
    for (const auto& axle : config_.tractorRear) {
        axleLoads_.push_back(loads_.tractorRear * axle.loadShare);
    }
    for (const auto& axle : config_.semitrailer) {
        axleLoads_.push_back(loads_.semitrailer * axle.loadShare);
    }
}

const TruthVehicleConfig& TruthVehicle::config() const noexcept {
    return config_;
}

std::size_t TruthVehicle::axleCount() const noexcept {
    return 1 + config_.tractorRear.size() + config_.semitrailer.size();
}

bool TruthVehicle::tractorOnly() const noexcept {
    return config_.semitrailer.empty();
}

TruthState TruthVehicle::initialState() const {
    TruthState state;
    state.slip.assign(axleCount(), 0.0);
    return state;
}

std::vector<double> TruthVehicle::pack(const TruthState& s) const {
    std::vector<double> packed(kSlipOffset + axleCount());
    packed[0] = s.x;
    packed[1] = s.y;
    packed[2] = s.heading;
    packed[3] = s.articulation;
    packed[4] = s.lateralVelocity;
    packed[5] = s.tractorYawRate;
    packed[6] = s.semitrailerYawRate;
    for (std::size_t i = 0; i < axleCount(); ++i) {
        packed[kSlipOffset + i] = s.slip[i];
    }
    return packed;
}

void TruthVehicle::unpack(const std::vector<double>& packed, TruthState& s) const {
    s.x = packed[0];
    s.y = packed[1];
    s.heading = packed[2];
    s.articulation = packed[3];
    s.lateralVelocity = packed[4];
    s.tractorYawRate = packed[5];
    s.semitrailerYawRate = packed[6];
    s.slip.resize(axleCount());
    for (std::size_t i = 0; i < axleCount(); ++i) {
        s.slip[i] = packed[kSlipOffset + i];
    }
}

void TruthVehicle::derivative(
    const std::vector<double>& y,
    const TruthInputs& in,
    std::vector<double>& rate,
    TruthOutputs* out) const {
    const auto& g = config_.geometry;
    const double speed = in.speed;
    const double heading = y[2];
    const double phi = y[3];
    const double v = y[4];
    const double r1 = y[5];
    const double r2 = y[6];
    const double vh = v - g.d1 * r1;
    const double cphi = std::cos(phi);
    const double sphi = std::sin(phi);
    // (S41): semitrailer CG velocity in its own frame
    const double semitrailerSpeed = speed * cphi - vh * sphi;
    const double vy2 = speed * sphi + vh * cphi - g.a2 * r2;

    const std::size_t n = axleCount();
    std::array<double, kMaximumAxles> steadySlip{};
    std::array<double, kMaximumAxles> force{};

    // Front axle: the compliance twist e * F1f / Ks reduces the wheel angle.
    const auto& front = config_.tractorFront;
    const double frontSideslip = std::atan2(v + g.a1 * r1, speed);
    const double compliance = config_.steeringStiffness > 0.0
                                  ? config_.steeringTotalTrail /
                                        config_.steeringStiffness
                                  : 0.0;
    double wheelSteering = in.steering;
    if (front.tyre.relaxationLength > 0.0) {
        force[0] = axleForce(front, y[kSlipOffset], axleLoads_[0], config_.tractorCgHeight);
        wheelSteering = in.steering - compliance * force[0];
        steadySlip[0] = wheelSteering - frontSideslip;
    } else {
        // Without lag the twist is implicit; |dF/dF| = C e / Ks < 1 makes the
        // fixed point a contraction.
        double frontForce = 0.0;
        for (int iteration = 0; iteration < 30; ++iteration) {
            wheelSteering = in.steering - compliance * frontForce;
            frontForce = axleForce(
                front, wheelSteering - frontSideslip, axleLoads_[0],
                config_.tractorCgHeight);
        }
        force[0] = frontForce;
        wheelSteering = in.steering - compliance * frontForce;
        steadySlip[0] = wheelSteering - frontSideslip;
    }

    std::size_t index = 1;
    double rearForce = 0.0;
    double rearMoment = 0.0;
    for (const auto& axle : config_.tractorRear) {
        steadySlip[index] = -std::atan2(v + axle.position * r1, speed);
        const double slip = axle.tyre.relaxationLength > 0.0
                                ? y[kSlipOffset + index]
                                : steadySlip[index];
        force[index] = axleForce(axle, slip, axleLoads_[index], config_.tractorCgHeight);
        rearForce += force[index];
        rearMoment += (axle.position + g.d1) * force[index];
        ++index;
    }
    double semitrailerForce = 0.0;
    double semitrailerMoment = 0.0;
    for (const auto& axle : config_.semitrailer) {
        steadySlip[index] =
            -std::atan2(vy2 + axle.position * r2, std::max(semitrailerSpeed, 0.1));
        const double slip = axle.tyre.relaxationLength > 0.0
                                ? y[kSlipOffset + index]
                                : steadySlip[index];
        force[index] =
            axleForce(axle, slip, axleLoads_[index], config_.semitrailerCgHeight);
        semitrailerForce += force[index];
        // Distance behind the hitch is a2 - position (position is negative).
        semitrailerMoment += (g.a2 - axle.position) * force[index];
        ++index;
    }

    const double m1 = g.m1;
    const double m2 = tractorOnly() ? 0.0 : g.m2;
    const double rollingForce =
        -config_.semitrailerRollingResistance * m2 * kGravity;
    const double bankAcceleration = kGravity * std::sin(in.bank);
    const double cosSteer = std::cos(wheelSteering);

    // (S42)-(S43) with dU/dt prescribed; the dU/dt column of the last row
    // moves to the right-hand side. Bank enters as the uniform in-plane field
    // g sin(bank) e_y1 on both units.
    const std::array<std::array<double, 3>, 3> mass{{
        {m1 + m2, -m2 * g.d1, -m2 * g.a2 * cphi},
        {m1 * g.d1, g.iz1, 0.0},
        {-m2 * g.a2 * cphi, m2 * g.a2 * g.d1 * cphi, g.iz2 + m2 * g.a2 * g.a2},
    }};
    const std::array<double, 3> generalized{
        force[0] * cosSteer + rearForce + semitrailerForce * cphi -
            rollingForce * sphi - (m1 + m2) * speed * r1 +
            m2 * g.a2 * r2 * r2 * sphi + (m1 + m2) * bankAcceleration,
        (g.a1 + g.d1) * force[0] * cosSteer + rearMoment -
            m1 * g.d1 * speed * r1 + m1 * g.d1 * bankAcceleration,
        -semitrailerMoment + m2 * g.a2 * speed * r1 * cphi -
            m2 * g.a2 * vh * r1 * sphi - m2 * g.a2 * bankAcceleration * cphi +
            m2 * g.a2 * sphi * in.acceleration,
    };
    // Alone, the first two rows with m2 = 0 are Newton and Euler about the
    // tractor CG; the semitrailer row has no mass.
    std::array<double, 3> accelerations{};
    if (tractorOnly()) {
        accelerations[0] = generalized[0] / m1;
        accelerations[1] = (generalized[1] - m1 * g.d1 * accelerations[0]) / g.iz1;
    } else {
        accelerations = solve3(mass, generalized);
    }

    rate.resize(kSlipOffset + n);
    std::fill(rate.begin(), rate.end(), 0.0);
    rate[0] = speed * std::cos(heading) - v * std::sin(heading);
    rate[1] = speed * std::sin(heading) + v * std::cos(heading);
    rate[2] = r1;
    rate[3] = tractorOnly() ? 0.0 : r1 - r2;
    rate[4] = accelerations[0];
    rate[5] = accelerations[1];
    rate[6] = accelerations[2];
    for (std::size_t i = 0; i < n; ++i) {
        const TruthTyre& tyre =
            i == 0 ? front.tyre
                   : (i <= config_.tractorRear.size()
                          ? config_.tractorRear[i - 1].tyre
                          : config_.semitrailer[i - 1 - config_.tractorRear.size()].tyre);
        if (tyre.relaxationLength > 0.0) {
            const double rolling = i <= config_.tractorRear.size()
                                       ? speed
                                       : std::max(semitrailerSpeed, 0.1);
            rate[kSlipOffset + i] =
                rolling / tyre.relaxationLength *
                (steadySlip[i] - y[kSlipOffset + i]);
        }
    }

    if (out != nullptr) {
        out->inputs = in;
        out->wheelSteering = wheelSteering;
        out->lateralVelocityRate = accelerations[0];
        out->tractorYawAcceleration = accelerations[1];
        out->semitrailerYawAcceleration = accelerations[2];
        out->specificForce = accelerations[0] + speed * r1 - bankAcceleration;
        out->semitrailerLateralVelocity = vy2;
        out->frontAxleForce = force[0];
        out->tractorRearForce = rearForce;
        out->semitrailerForce = semitrailerForce;
        out->hitchLateralForce = m1 * (accelerations[0] + speed * r1) -
                                 force[0] * cosSteer - rearForce -
                                 m1 * bankAcceleration;
    }
}

void TruthVehicle::step(
    TruthState& state,
    double time,
    double h,
    const TruthInputProfile& profile) const {
    // Reused across steps; one vehicle is stepped from one thread.
    thread_local std::vector<double> y;
    thread_local std::vector<double> k1;
    thread_local std::vector<double> k2;
    thread_local std::vector<double> k3;
    thread_local std::vector<double> k4;
    thread_local std::vector<double> stage;
    y = pack(state);
    const std::size_t size = y.size();
    stage.resize(size);

    derivative(y, profile(time), k1, nullptr);
    for (std::size_t i = 0; i < size; ++i) {
        stage[i] = y[i] + 0.5 * h * k1[i];
    }
    derivative(stage, profile(time + 0.5 * h), k2, nullptr);
    for (std::size_t i = 0; i < size; ++i) {
        stage[i] = y[i] + 0.5 * h * k2[i];
    }
    derivative(stage, profile(time + 0.5 * h), k3, nullptr);
    for (std::size_t i = 0; i < size; ++i) {
        stage[i] = y[i] + h * k3[i];
    }
    derivative(stage, profile(time + h), k4, nullptr);
    for (std::size_t i = 0; i < size; ++i) {
        stage[i] = y[i] + h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }
    unpack(stage, state);
}

TruthOutputs TruthVehicle::evaluate(
    const TruthState& state,
    double time,
    const TruthInputs& inputs) const {
    TruthOutputs out;
    out.time = time;
    out.state = state;
    std::vector<double> rate;
    derivative(pack(state), inputs, rate, &out);
    return out;
}

truck_model::CorneringStiffness TruthVehicle::linearizedStiffness() const {
    truck_model::CorneringStiffness stiffness;
    const double frontTyres = axleStiffness(config_.tractorFront, axleLoads_[0]);
    stiffness.tractorFront =
        config_.steeringStiffness > 0.0
            ? frontTyres / (1.0 + frontTyres * config_.steeringTotalTrail /
                                      config_.steeringStiffness)
            : frontTyres;
    std::size_t index = 1;
    for (const auto& axle : config_.tractorRear) {
        stiffness.tractorRear += axleStiffness(axle, axleLoads_[index++]);
    }
    for (const auto& axle : config_.semitrailer) {
        stiffness.semitrailer += axleStiffness(axle, axleLoads_[index++]);
    }
    return stiffness;
}

truck_model::Parameters TruthVehicle::equivalentParameters(double speed) const {
    auto p = truck_model::withStiffness(config_.geometry, linearizedStiffness());
    p.vx = speed;
    // Stiffness-weighted radius of gyration of each group about the (K27)
    // axle position: J = sum C_j (x_j - x_c)^2 = C rho^2.
    const auto radius = [this](const std::vector<TruthAxle>& group, double centre,
                               std::size_t firstIndex) {
        double stiffness = 0.0;
        double moment = 0.0;
        for (std::size_t j = 0; j < group.size(); ++j) {
            const double c = axleStiffness(group[j], axleLoads_[firstIndex + j]);
            stiffness += c;
            moment += c * (group[j].position - centre) * (group[j].position - centre);
        }
        return std::sqrt(moment / stiffness);
    };
    p.tractorRearGroupRadius = radius(config_.tractorRear, -config_.geometry.b1, 1);
    if (tractorOnly()) {
        p.m2 = 0.0;
        p.iz2 = 0.0;
        p.semitrailerGroupRadius = 0.0;
        return p;
    }
    p.semitrailerGroupRadius =
        radius(config_.semitrailer, -config_.geometry.b2, 1 + config_.tractorRear.size());
    return p;
}

double TruthVehicle::lateralAccelerationGain(double speed) const {
    if (tractorOnly()) {
        const auto p = equivalentParameters(speed);
        const auto loads = truck_model::tractorOnlyAxleLoads(p);
        const double understeer = loads.tractorFront / (kGravity * p.c1f) -
                                  loads.tractorRear / (kGravity * p.c1r);
        return speed * speed /
               (truck_model::tractorOnlyEquivalentWheelbase(p) + understeer * speed * speed);
    }
    const auto equivalent = equivalentParameters(speed);
    const auto coordinates = truck_model::steadyStateCoordinates(equivalent);
    const double wheelbase = truck_model::equivalentWheelbases(equivalent).tractor;
    return speed * speed /
           (wheelbase + coordinates.understeerGradient * speed * speed);
}

}  // namespace stiffness_study
