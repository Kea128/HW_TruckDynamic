// Tests for the cornering-stiffness estimation layer (docs/5). Each test names
// the equation or claim of the report it checks.
#include "campaign.hpp"
#include "cornering_stiffness_identifier.hpp"
#include "manoeuvres.hpp"
#include "online_stiffness_identifier.hpp"
#include "online_switching.hpp"
#include "periodic_pso_identifier.hpp"
#include "sensor_model.hpp"
#include "truth_vehicle.hpp"

#include "truck_model/articulated_vehicle.hpp"
#include "truck_model/dense_linear_algebra.hpp"
#include "truck_model/deterministic_random.hpp"
#include "truck_model/linear_discretization.hpp"
#include "truck_model/matrix_exponential.hpp"
#include "truck_model/online_stiffness_adapter.hpp"
#include "truck_model/online_stiffness_identifier.hpp"
#include "truck_model/periodic_direct_identifier.hpp"
#include "truck_model/steady_state_gradient.hpp"
#include "truck_model/stiffness_direct_calibration.hpp"
#include "truck_model/stiffness_identification.hpp"
#include "truck_model/stiffness_model.hpp"
#include "truck_model/tractor_direct_calibration.hpp"
#include "truck_model/tractor_prediction_error.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numeric>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr double kDeg = 0.017453292519943295;

void require(bool condition, const std::string& message) {
    if (!condition) {
        std::cerr << "FAILED: " << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

void expectRelative(
    double actual,
    double expected,
    double tolerance,
    const std::string& message) {
    const double scale = std::max(std::abs(expected), 1.0e-300);
    if (!(std::abs(actual - expected) <= tolerance * scale)) {
        std::cerr << "FAILED: " << message << ": expected " << expected
                  << ", got " << actual << '\n';
        std::exit(EXIT_FAILURE);
    }
}

void expectAbsolute(
    double actual,
    double expected,
    double tolerance,
    const std::string& message) {
    if (!(std::abs(actual - expected) <= tolerance)) {
        std::cerr << "FAILED: " << message << ": expected " << expected
                  << ", got " << actual << '\n';
        std::exit(EXIT_FAILURE);
    }
}

truck_model::Parameters repoParameters() {
    truck_model::Parameters p;
    p.m1 = 8000.0;
    p.iz1 = 25000.0;
    p.a1 = 1.5;
    p.b1 = 2.5;
    p.c1f = 220000.0;
    p.c1r = 300000.0;
    p.m2 = 18000.0;
    p.iz2 = 140000.0;
    p.a2 = 4.0;
    p.b2 = 3.0;
    p.c2r = 500000.0;
    p.d1 = p.b1;
    p.vx = 15.0;
    return p;
}

// Steady state of (K27) for a constant steering angle: A x = -B delta.
truck_model::Vector<4> steadyState(const truck_model::Parameters& p, double delta) {
    const auto model = truck_model::buildDynamicModel(p);
    truck_model::DenseMatrix a(4, 4);
    std::vector<double> rhs(4);
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            a(i, j) = model.a[i][j];
        }
        rhs[i] = -model.b[i] * delta;
    }
    // Gaussian elimination with partial pivoting.
    std::vector<std::size_t> order{0, 1, 2, 3};
    for (std::size_t c = 0; c < 4; ++c) {
        std::size_t pivot = c;
        for (std::size_t r = c + 1; r < 4; ++r) {
            if (std::abs(a(r, c)) > std::abs(a(pivot, c))) {
                pivot = r;
            }
        }
        for (std::size_t k = 0; k < 4; ++k) {
            std::swap(a(c, k), a(pivot, k));
        }
        std::swap(rhs[c], rhs[pivot]);
        for (std::size_t r = c + 1; r < 4; ++r) {
            const double f = a(r, c) / a(c, c);
            for (std::size_t k = c; k < 4; ++k) {
                a(r, k) -= f * a(c, k);
            }
            rhs[r] -= f * rhs[c];
        }
    }
    truck_model::Vector<4> x{};
    for (std::size_t ii = 4; ii-- > 0;) {
        double v = rhs[ii];
        for (std::size_t k = ii + 1; k < 4; ++k) {
            v -= a(ii, k) * x[k];
        }
        x[ii] = v / a(ii, ii);
    }
    return x;
}

// (S6): the three static axle loads add up to the total weight.
void testAxleLoadsBalance() {
    const auto p = repoParameters();
    const auto loads = truck_model::staticAxleLoads(p);
    expectRelative(
        loads.tractorFront + loads.tractorRear + loads.semitrailer,
        (p.m1 + p.m2) * truck_model::kStiffnessGravity,
        1.0e-12,
        "axle loads must carry the total weight");
    expectRelative(loads.tractorFront, 49050.0, 1.0e-9, "W1f of the repo vehicle");
    expectRelative(loads.tractorRear, 105107.142857142857, 1.0e-9, "W1r of the repo vehicle");
    expectRelative(loads.semitrailer, 100902.857142857143, 1.0e-9, "W2r of the repo vehicle");
}

// (S12)-(S17): coordinates round-trip and the analytic Jacobian.
void testCoordinateRoundTripAndJacobian() {
    const auto p = repoParameters();
    const auto loads = truck_model::staticAxleLoads(p);
    const auto stiffness = truck_model::stiffnessOf(p);
    const auto c = truck_model::coordinatesFromStiffness(loads, stiffness);
    const auto back = truck_model::stiffnessFromCoordinates(loads, c);
    expectRelative(back.tractorFront, stiffness.tractorFront, 1.0e-12, "C1f round trip");
    expectRelative(back.tractorRear, stiffness.tractorRear, 1.0e-12, "C1r round trip");
    expectRelative(back.semitrailer, stiffness.semitrailer, 1.0e-12, "C2r round trip");

    const auto jacobian = truck_model::stiffnessJacobian(loads, c);
    const double h = 1.0e-8;
    for (std::size_t column = 0; column < 3; ++column) {
        auto plus = c;
        auto minus = c;
        double* fieldPlus = column == 0   ? &plus.understeerGradient
                            : column == 1 ? &plus.articulationGradient
                                          : &plus.slipLevel;
        double* fieldMinus = column == 0   ? &minus.understeerGradient
                             : column == 1 ? &minus.articulationGradient
                                           : &minus.slipLevel;
        *fieldPlus += h;
        *fieldMinus -= h;
        const auto cp = truck_model::stiffnessFromCoordinates(loads, plus);
        const auto cm = truck_model::stiffnessFromCoordinates(loads, minus);
        const double numeric[3] = {
            (cp.tractorFront - cm.tractorFront) / (2.0 * h),
            (cp.tractorRear - cm.tractorRear) / (2.0 * h),
            (cp.semitrailer - cm.semitrailer) / (2.0 * h)};
        for (std::size_t row = 0; row < 3; ++row) {
            expectAbsolute(
                jacobian[row][column], numeric[row],
                1.0e-5 * std::abs(numeric[row]) + 1.0,
                "stiffness Jacobian column " + std::to_string(column));
        }
    }
    require(
        !truck_model::coordinatesAdmissible({0.0, 0.0, -1.0e-3}),
        "negative slip level must be rejected");
}

// (S9)-(S14): in steady state delta - L1eq r/U = K1 ay and
// phi - Larm,eq r/U = K2 ay at every speed, with ay = U r. Single axles give
// L1eq = L1 and Larm,eq = L2 - lh; axle groups add the terms of (S13).
void testSteadyStateRelationsMatchK27() {
    for (const double groupScale : {0.0, 1.0}) {
        for (const double speed : {8.0, 12.0, 16.0}) {
            auto p = repoParameters();
            p.vx = speed;
            p.d1 = 2.1;  // off-axle hitch so that lh = b1 - d1 != 0 is exercised
            p.tractorRearGroupRadius = groupScale * 0.66;    // tandem, 1.32 m
            p.semitrailerGroupRadius = groupScale * 1.0696;   // tri-axle, 1.31 m
            const auto c = truck_model::steadyStateCoordinates(p);
            const auto wheelbases = truck_model::equivalentWheelbases(p);
            if (groupScale == 0.0) {
                expectRelative(wheelbases.tractor, p.a1 + p.b1, 1.0e-15, "single-axle L1eq");
            }
            const double delta = 0.01;
            const auto x = steadyState(p, delta);
            const double r = x[1];
            require(std::abs(x[1] - x[2]) < 1.0e-12, "steady state needs r1 = r2");
            const double ay = speed * r;
            expectRelative(
                delta - wheelbases.tractor * r / speed,
                c.understeerGradient * ay,
                1.0e-9,
                "steady-state steering relation (S10)");
            expectRelative(
                x[3] - wheelbases.articulation * r / speed,
                c.articulationGradient * ay,
                1.0e-9,
                "steady-state articulation relation (S11)");
        }
    }
}

// (S15): the 17.55 m/s critical speed of the repo vehicle is sqrt(-L1/K1), and
// only C1r of the repo parameters drives it.
void testCriticalSpeedFromUndersteerGradient() {
    const auto p = repoParameters();
    const double critical = truck_model::criticalSpeed(p);
    expectAbsolute(critical, 17.55, 0.01, "critical speed of the repo vehicle");
    auto below = p;
    below.vx = critical - 0.05;
    auto above = p;
    above.vx = critical + 0.05;
    const auto det = [](const truck_model::Parameters& q) {
        const auto m = truck_model::buildDynamicModel(q);
        truck_model::DenseMatrix a(4, 4);
        for (std::size_t i = 0; i < 4; ++i) {
            for (std::size_t j = 0; j < 4; ++j) {
                a(i, j) = m.a[i][j];
            }
        }
        // Laplace-free determinant by elimination.
        double d = 1.0;
        for (std::size_t c = 0; c < 4; ++c) {
            std::size_t pivot = c;
            for (std::size_t r = c + 1; r < 4; ++r) {
                if (std::abs(a(r, c)) > std::abs(a(pivot, c))) {
                    pivot = r;
                }
            }
            if (pivot != c) {
                for (std::size_t k = 0; k < 4; ++k) {
                    std::swap(a(c, k), a(pivot, k));
                }
                d = -d;
            }
            d *= a(c, c);
            for (std::size_t r = c + 1; r < 4; ++r) {
                const double f = a(r, c) / a(c, c);
                for (std::size_t k = c; k < 4; ++k) {
                    a(r, k) -= f * a(c, k);
                }
            }
        }
        return d;
    };
    require(det(below) * det(above) < 0.0, "det(A_p) must change sign at U_crit");

    const auto loads = truck_model::staticAxleLoads(p);
    auto stiffness = truck_model::stiffnessOf(p);
    stiffness.tractorRear = 5.73 * loads.tractorRear;
    require(
        std::isinf(truck_model::criticalSpeed(truck_model::withStiffness(p, stiffness))),
        "load-proportional C1r removes the critical speed");
}

// Section 3.6: shifting all D_i by the same amount leaves the steady-state
// gains unchanged but changes the dynamics.
void testSteadyStateNullDirection() {
    const auto p = repoParameters();
    const auto loads = truck_model::staticAxleLoads(p);
    auto c = truck_model::steadyStateCoordinates(p);
    c.slipLevel *= 1.3;
    const auto shifted = truck_model::withStiffness(
        p, truck_model::stiffnessFromCoordinates(loads, c));
    const auto x0 = steadyState(p, 0.01);
    const auto x1 = steadyState(shifted, 0.01);
    expectRelative(x1[1], x0[1], 1.0e-9, "steady yaw rate is blind to the slip level");
    expectRelative(x1[3], x0[3], 1.0e-9, "steady articulation is blind to the slip level");
    require(
        std::abs(x1[0] - x0[0]) > 1.0e-4,
        "steady sideslip must change with the slip level");
    const auto a0 = truck_model::buildDynamicModel(p).a;
    const auto a1 = truck_model::buildDynamicModel(shifted).a;
    require(std::abs(a0[1][1] - a1[1][1]) > 1.0e-3, "dynamics must change with the slip level");
}

// (B1)-(B5): prior from tyre data.
void testPriorMatchesHandComputation() {
    const auto p = repoParameters();
    truck_model::StiffnessPriorConfig config;
    for (auto* axle : {&config.tractorFront, &config.tractorRear, &config.semitrailer}) {
        axle->loadSensitivity = 0.0;
        axle->corneringCoefficient = 5.73;
    }
    config.steering.steeringStiffness = 0.0;
    const auto prior = truck_model::buildStiffnessPrior(p, config);
    expectRelative(prior.stiffness.tractorFront, 5.73 * 49050.0, 1.0e-12, "prior C1f");
    expectRelative(prior.stiffness.tractorRear, 5.73 * 105107.142857142857, 1.0e-12, "prior C1r");
    expectRelative(prior.coordinates.understeerGradient + 1.0, 1.0, 1.0e-12,
                   "equal cornering coefficients give K1 = 0");

    config.steering = {0.05, 1.0e5};
    const auto compliant = truck_model::buildStiffnessPrior(p, config);
    const double tyres = 5.73 * 49050.0;
    expectRelative(
        compliant.stiffness.tractorFront,
        tyres / (1.0 + tyres * 0.05 / 1.0e5),
        1.0e-12,
        "steering compliance (B3)");
    require(
        compliant.coordinates.understeerGradient > 0.0,
        "steering compliance must add understeer");
    for (std::size_t i = 0; i < 3; ++i) {
        require(compliant.coordinateCovariance[i][i] > 0.0, "prior covariance diagonal");
    }
}

// Truth vehicle stripped down to (K27): no lag, no load transfer, no rolling
// resistance, one semitrailer axle, tyres kept in their linear range. Only the
// exact kinematics of (S41)-(S43) remain, which are second order.
stiffness_study::TruthVehicleConfig linearTruthConfig(const truck_model::Parameters& geometry) {
    auto config = stiffness_study::defaultTruthVehicle(geometry);
    const auto linearize = [](stiffness_study::TruthTyre& tyre) {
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

// Section 10.4: with lag, load transfer, rolling resistance and the axle
// spread removed and the tyres kept linear, the truth vehicle must reproduce
// (K27) with its own linearized stiffness.
void testTruthVehicleMatchesK27WhenLinear() {
    const auto geometry = repoParameters();
    const stiffness_study::TruthVehicle truth(linearTruthConfig(geometry));

    const double speed = 15.0;
    const auto manoeuvre = stiffness_study::sineSteer(truth, speed, 0.05, 0.4, 3);
    const auto profile = manoeuvre.profile();
    const auto k27 = truck_model::buildDynamicModel(truth.equivalentParameters(speed));
    const double h = 0.002;
    const auto zoh = truck_model::discretizeZeroOrderHold(k27, h);

    auto state = truth.initialState();
    truck_model::Vector<4> x{};
    double errorR1 = 0.0;
    double normR1 = 0.0;
    double errorPhi = 0.0;
    double normPhi = 0.0;
    const auto steps = static_cast<std::size_t>(manoeuvre.duration() / h);
    for (std::size_t i = 0; i < steps; ++i) {
        const double t = static_cast<double>(i) * h;
        const double delta = profile(t + 0.5 * h).steering;
        truth.step(state, t, h, profile);
        auto next = truck_model::multiply(zoh.a, x);
        for (std::size_t k = 0; k < 4; ++k) {
            next[k] += zoh.b[k] * delta;
        }
        x = next;
        errorR1 += (state.tractorYawRate - x[1]) * (state.tractorYawRate - x[1]);
        normR1 += x[1] * x[1];
        errorPhi += (state.articulation - x[3]) * (state.articulation - x[3]);
        normPhi += x[3] * x[3];
    }
    const double relativeR1 = std::sqrt(errorR1 / normR1);
    const double relativePhi = std::sqrt(errorPhi / normPhi);
    if (!(relativeR1 < 0.01) || !(relativePhi < 0.01)) {
        std::cerr << "truth vs K27 relative RMS: r1 " << relativeR1 << ", phi "
                  << relativePhi << '\n';
        std::exit(EXIT_FAILURE);
    }
}

// Section 3.4: a linear truth with the three-axle semitrailer group matches the
// (K27) model only once the group's yaw damping C2r rho^2 is included.
void testTriAxleGroupNeedsGroupTerm() {
    const auto geometry = repoParameters();
    auto config = linearTruthConfig(geometry);
    config.semitrailer = stiffness_study::defaultTruthVehicle(geometry).semitrailer;
    for (auto& axle : config.semitrailer) {
        axle.tyre.relaxationLength = 0.0;
        axle.tyre.peakFriction = 50.0;
        axle.tyre.frictionLoadSensitivity = 0.0;
        axle.tyre.curvatureFactor = 0.0;
    }
    const stiffness_study::TruthVehicle truth(config);
    const double speed = 15.0;
    const auto extended = truth.equivalentParameters(speed);
    expectRelative(extended.semitrailerGroupRadius, 1.31 * std::sqrt(2.0 / 3.0), 1.0e-9,
                   "tri-axle radius of gyration");
    auto single = extended;
    single.semitrailerGroupRadius = 0.0;

    const auto manoeuvre = stiffness_study::sineSteer(truth, speed, 0.05, 0.25, 3);
    const auto profile = manoeuvre.profile();
    const double h = 0.002;
    const auto zohExtended =
        truck_model::discretizeZeroOrderHold(truck_model::buildDynamicModel(extended), h);
    const auto zohSingle =
        truck_model::discretizeZeroOrderHold(truck_model::buildDynamicModel(single), h);
    auto state = truth.initialState();
    truck_model::Vector<4> xe{};
    truck_model::Vector<4> xs{};
    double errorExtended = 0.0;
    double errorSingle = 0.0;
    double norm = 0.0;
    const auto steps = static_cast<std::size_t>(manoeuvre.duration() / h);
    for (std::size_t i = 0; i < steps; ++i) {
        const double t = static_cast<double>(i) * h;
        const double delta = profile(t + 0.5 * h).steering;
        truth.step(state, t, h, profile);
        auto ne = truck_model::multiply(zohExtended.a, xe);
        auto ns = truck_model::multiply(zohSingle.a, xs);
        for (std::size_t k = 0; k < 4; ++k) {
            ne[k] += zohExtended.b[k] * delta;
            ns[k] += zohSingle.b[k] * delta;
        }
        xe = ne;
        xs = ns;
        errorExtended += std::pow(state.articulation - xe[3], 2);
        errorSingle += std::pow(state.articulation - xs[3], 2);
        norm += xe[3] * xe[3];
    }
    const double relativeExtended = std::sqrt(errorExtended / norm);
    const double relativeSingle = std::sqrt(errorSingle / norm);
    if (!(relativeExtended < 0.01) || !(relativeSingle > 0.03)) {
        std::cerr << "tri-axle articulation RMS: with group term " << relativeExtended
                  << ", single-axle (K27) " << relativeSingle << '\n';
        std::exit(EXIT_FAILURE);
    }
}

// Section 10.4: lidar packets arrive 100-400 ms after the scan, in arrival
// order, and the IMU channels are sampled at 20 Hz.
void testSensorModelTiming() {
    const auto geometry = repoParameters();
    const stiffness_study::TruthVehicle truth(stiffness_study::defaultTruthVehicle(geometry));
    const auto manoeuvre = stiffness_study::sineSteer(truth, 15.0, 1.0, 0.3, 2);
    stiffness_study::SensorConfig sensors;
    const auto run = stiffness_study::simulateRun(truth, manoeuvre, sensors);
    require(run.segment.samples.size() == run.truth.size(), "one truth record per sample");
    expectAbsolute(
        run.segment.samples[1].time - run.segment.samples[0].time, 0.05, 1.0e-12,
        "20 Hz samples");
    require(!run.segment.lidar.empty(), "lidar packets expected");
    for (std::size_t i = 0; i < run.segment.lidar.size(); ++i) {
        const double delay = run.segment.lidar[i].arrivalTime - run.lidarScanTimes[i];
        require(delay >= 0.1 - 1.0e-12 && delay <= 0.4 + 1.0e-12, "lidar delay range");
        if (i > 0) {
            require(
                run.segment.lidar[i].arrivalTime >= run.segment.lidar[i - 1].arrivalTime,
                "lidar packets in arrival order");
        }
    }
}

// Concatenates several simulated runs of one vehicle into segments.
std::vector<truck_model::IdentificationSegment> simulateSegments(
    const stiffness_study::TruthVehicle& truth,
    const std::vector<stiffness_study::ManoeuvreProfile>& manoeuvres,
    stiffness_study::SensorConfig sensors) {
    std::vector<truck_model::IdentificationSegment> segments;
    for (const auto& manoeuvre : manoeuvres) {
        segments.push_back(stiffness_study::simulateRun(truth, manoeuvre, sensors).segment);
        ++sensors.seed;
    }
    return segments;
}

// Appendix B.2: the regression recovers K1, K2, the offsets and the accelerometer
// scale of an exact (K27) vehicle from quasi-steady staircases.
void testGradientRegressionRecoversGradients() {
    const auto geometry = repoParameters();
    const stiffness_study::TruthVehicle truth(linearTruthConfig(geometry));
    const auto expected = truck_model::coordinatesFromStiffness(
        truck_model::staticAxleLoads(geometry), truth.linearizedStiffness());
    std::vector<stiffness_study::ManoeuvreProfile> manoeuvres;
    for (const double speed : {12.0, 18.0}) {
        manoeuvres.push_back(stiffness_study::quasiSteadyStaircase(
            truth, speed, {0.5, 1.0, 1.5, 2.0}, 6.0, 3.0));
    }
    stiffness_study::SensorConfig sensors;
    const auto segments = simulateSegments(truth, manoeuvres, sensors);

    truck_model::GradientRegressionConfig config;
    // The gyro bias comes from a standstill calibration (appendix B.2.6);
    // otherwise it leaks into every intercept as -L1 b_r / U.
    config.yawRateBias = sensors.yawRateBias;
    const auto first = truck_model::SteadyStateGradientEstimator::fit(geometry, segments, config);
    require(first.accelerometer.valid, "accelerometer fit must be valid");
    const double scale = 1.0 + truck_model::kStiffnessGravity * sensors.rollGradient;
    expectRelative(first.accelerometer.gradient, scale, 0.01, "accelerometer scale (B11)");
    expectAbsolute(first.accelerometer.offset, sensors.accelerationBias, 0.02,
                   "accelerometer bias (B11)");
    config.accelerometerScale = first.accelerometer.gradient;
    config.accelerometerBias = first.accelerometer.offset;
    const auto fit = truck_model::SteadyStateGradientEstimator::fit(geometry, segments, config);
    require(fit.steering.valid && fit.articulation.valid, "both regressions must be valid");
    const double tolerance = 0.03 * kDeg;  // 0.03 deg per m/s^2
    expectAbsolute(fit.steering.gradient, expected.understeerGradient, tolerance,
                   "K1 from the steering regression (S10)");
    expectAbsolute(fit.articulation.gradient, expected.articulationGradient, tolerance,
                   "K2 from the articulation regression (S11)");
    expectAbsolute(fit.steering.offset, sensors.steeringOffset, 0.05 * kDeg,
                   "steering offset");
    expectAbsolute(fit.articulation.offset, sensors.lidarOffset, 0.15 * kDeg,
                   "lidar offset");
}

// (B30): the sum of normalized squared Kalman innovations equals the minimum
// of the batch least-squares cost over all state trajectories.
void testInnovationCostEqualsBatchLeastSquares() {
    const std::size_t steps = 25;
    const double f[2][2] = {{0.95, 0.10}, {-0.20, 0.90}};
    const double q[2][2] = {{0.04, 0.01}, {0.01, 0.09}};
    const double hRow[2] = {1.0, 0.5};
    const double r = 0.3;
    const double m0[2] = {0.2, -0.1};
    const double p0[2][2] = {{0.5, 0.1}, {0.1, 0.4}};
    truck_model::DeterministicRandom random(11);
    std::vector<double> y(steps);
    for (auto& value : y) {
        value = random.normal();
    }

    // Kalman filter.
    double x[2] = {m0[0], m0[1]};
    double p[2][2] = {{p0[0][0], p0[0][1]}, {p0[1][0], p0[1][1]}};
    double profile = 0.0;
    for (std::size_t k = 0; k < steps; ++k) {
        const double ph[2] = {p[0][0] * hRow[0] + p[0][1] * hRow[1],
                              p[1][0] * hRow[0] + p[1][1] * hRow[1]};
        const double s = hRow[0] * ph[0] + hRow[1] * ph[1] + r;
        const double nu = y[k] - (hRow[0] * x[0] + hRow[1] * x[1]);
        profile += nu * nu / s;
        for (int i = 0; i < 2; ++i) {
            x[i] += ph[i] * nu / s;
        }
        for (int i = 0; i < 2; ++i) {
            for (int j = 0; j < 2; ++j) {
                p[i][j] -= ph[i] * ph[j] / s;
            }
        }
        const double xp[2] = {f[0][0] * x[0] + f[0][1] * x[1], f[1][0] * x[0] + f[1][1] * x[1]};
        double fp[2][2];
        for (int i = 0; i < 2; ++i) {
            for (int j = 0; j < 2; ++j) {
                fp[i][j] = f[i][0] * p[0][j] + f[i][1] * p[1][j];
            }
        }
        for (int i = 0; i < 2; ++i) {
            for (int j = 0; j < 2; ++j) {
                p[i][j] = fp[i][0] * f[j][0] + fp[i][1] * f[j][1] + q[i][j];
            }
            x[i] = xp[i];
        }
    }

    // Batch least squares over X = [x_0 ... x_{N-1}] by the normal equations.
    const std::size_t n = 2 * steps;
    truck_model::DenseMatrix normal(n, n);
    std::vector<double> rhs(n, 0.0);
    const double detP = p0[0][0] * p0[1][1] - p0[0][1] * p0[1][0];
    const double p0i[2][2] = {{p0[1][1] / detP, -p0[0][1] / detP},
                              {-p0[1][0] / detP, p0[0][0] / detP}};
    const double detQ = q[0][0] * q[1][1] - q[0][1] * q[1][0];
    const double qi[2][2] = {{q[1][1] / detQ, -q[0][1] / detQ},
                             {-q[1][0] / detQ, q[0][0] / detQ}};
    for (int i = 0; i < 2; ++i) {
        for (int j = 0; j < 2; ++j) {
            normal(i, j) += p0i[i][j];
            rhs[i] += p0i[i][j] * m0[j];
        }
    }
    for (std::size_t k = 0; k < steps; ++k) {
        for (int i = 0; i < 2; ++i) {
            for (int j = 0; j < 2; ++j) {
                normal(2 * k + i, 2 * k + j) += hRow[i] * hRow[j] / r;
            }
            rhs[2 * k + i] += hRow[i] * y[k] / r;
        }
    }
    // (x_{k+1} - F x_k)^T Q^-1 (x_{k+1} - F x_k) with blocks [-F I].
    for (std::size_t k = 0; k + 1 < steps; ++k) {
        double block[2][4];
        for (int i = 0; i < 2; ++i) {
            block[i][0] = -f[i][0];
            block[i][1] = -f[i][1];
            block[i][2] = i == 0 ? 1.0 : 0.0;
            block[i][3] = i == 1 ? 1.0 : 0.0;
        }
        for (int a = 0; a < 4; ++a) {
            for (int b = 0; b < 4; ++b) {
                double value = 0.0;
                for (int i = 0; i < 2; ++i) {
                    for (int j = 0; j < 2; ++j) {
                        value += block[i][a] * qi[i][j] * block[j][b];
                    }
                }
                normal(2 * k + static_cast<std::size_t>(a), 2 * k + static_cast<std::size_t>(b)) += value;
            }
        }
    }
    truck_model::DenseMatrix lower;
    require(truck_model::choleskyFactor(normal, lower), "batch normal matrix must be SPD");
    const auto xs = truck_model::choleskySolve(lower, rhs);
    double batch = 0.0;
    {
        const double d[2] = {xs[0] - m0[0], xs[1] - m0[1]};
        for (int i = 0; i < 2; ++i) {
            for (int j = 0; j < 2; ++j) {
                batch += d[i] * p0i[i][j] * d[j];
            }
        }
    }
    for (std::size_t k = 0; k < steps; ++k) {
        const double residual = y[k] - hRow[0] * xs[2 * k] - hRow[1] * xs[2 * k + 1];
        batch += residual * residual / r;
        if (k + 1 < steps) {
            const double w[2] = {
                xs[2 * k + 2] - f[0][0] * xs[2 * k] - f[0][1] * xs[2 * k + 1],
                xs[2 * k + 3] - f[1][0] * xs[2 * k] - f[1][1] * xs[2 * k + 1]};
            for (int i = 0; i < 2; ++i) {
                for (int j = 0; j < 2; ++j) {
                    batch += w[i] * qi[i][j] * w[j];
                }
            }
        }
    }
    expectRelative(profile, batch, 1.0e-9, "innovation cost equals batch least squares");
}

// Appendix B.3 on an (almost) exact (K27) vehicle: scoring from a 15 % off start
// recovers the tractor stiffnesses to 2 %, C2r within three posterior standard
// deviations, and the innovations are consistent with the noise model. A
// Monte Carlo over seeds (appendix B.7.3) shows the C2r estimate is unbiased
// with a spread below the reported sigma; a single seed can still sit at
// 2-3 sigma, which is why C2r is checked against its own posterior.
void testPredictionErrorRecoversExactModel() {
    const auto geometry = repoParameters();
    const stiffness_study::TruthVehicle truth(linearTruthConfig(geometry));
    const auto loads = truck_model::staticAxleLoads(geometry);
    const auto truthStiffness = truth.linearizedStiffness();
    const std::vector<stiffness_study::ManoeuvreProfile> manoeuvres{
        stiffness_study::pseudoRandomSteer(truth, 15.0, 1.0, 0.05, 1.5, 60.0, 3),
        stiffness_study::sineSteer(truth, 15.0, 1.5, 0.3, 4)};
    stiffness_study::SensorConfig sensors;
    sensors.rollGradient = 0.0;
    sensors.seed = 1000;
    const auto segments = simulateSegments(truth, manoeuvres, sensors);

    truck_model::PredictionErrorConfig config;
    config.lateralVelocityDensity = 1.0e-4;
    config.yawRateDensity = 1.0e-6;
    config.semitrailerYawRateDensity = 1.0e-6;
    config.disturbanceDensity = 1.0e-4;
    const truck_model::PredictionErrorProblem problem(geometry, segments, config);

    auto start = truck_model::stiffnessOf(truth.equivalentParameters(15.0));
    start.tractorFront *= 1.15;
    start.tractorRear *= 0.85;
    start.semitrailer *= 1.15;
    const auto startCoordinates = truck_model::coordinatesFromStiffness(loads, start);
    const std::vector<double> theta0{
        startCoordinates.understeerGradient, startCoordinates.articulationGradient,
        startCoordinates.slipLevel};
    truck_model::DenseMatrix weak(3, 3);
    for (std::size_t i = 0; i < 3; ++i) {
        weak(i, i) = 1.0e-6 / (0.02 * 0.02);  // practically uninformative
    }
    truck_model::ScoringOptions options;
    options.scale = {1.0e-3, 1.0e-3, 1.0e-3};
    const truck_model::ResidualFunction residuals = [&](const std::vector<double>& t) {
        return problem.evaluate({t[0], t[1], t[2]}, 0.25, true);
    };
    const auto solved = truck_model::fisherScoring(residuals, theta0, theta0, weak, options);
    require(solved.converged, "scoring must converge on exact data");
    const truck_model::StiffnessCoordinates solution{
        solved.parameters[0], solved.parameters[1], solved.parameters[2]};
    const auto estimate = truck_model::stiffnessFromCoordinates(loads, solution);
    expectRelative(estimate.tractorFront, truthStiffness.tractorFront, 0.02, "PEM C1f");
    expectRelative(estimate.tractorRear, truthStiffness.tractorRear, 0.02, "PEM C1r");
    // D2r = l - K2, so var(D2r) = var(l) + var(K2) - 2 cov(l, K2).
    const double semitrailerSlip = solution.slipLevel - solution.articulationGradient;
    const double semitrailerSigma =
        std::sqrt(solved.covariance(1, 1) + solved.covariance(2, 2) -
                  2.0 * solved.covariance(1, 2)) / semitrailerSlip;
    expectRelative(estimate.semitrailer, truthStiffness.semitrailer,
                   std::max(3.0 * semitrailerSigma, 0.01), "PEM C2r within 3 sigma");
    const auto atSolution = problem.evaluate(
        {solved.parameters[0], solved.parameters[1], solved.parameters[2]}, 0.25);
    const double normalized =
        atSolution.sumSquares / static_cast<double>(atSolution.measurements);
    require(normalized > 0.8 && normalized < 1.3,
            "normalized innovations must be consistent with the noise model");
}

// Stage E (appendix B.5) on an (almost) exact (K27) vehicle: the multi-step criterion is
// smallest near the truth, rejects inadmissible coordinates and, started 15 %
// off, recovers the stiffnesses.
void testMultiStepRecoversExactModel() {
    const auto geometry = repoParameters();
    const stiffness_study::TruthVehicle truth(linearTruthConfig(geometry));
    const auto loads = truck_model::staticAxleLoads(geometry);
    const auto truthStiffness = truth.linearizedStiffness();
    const std::vector<stiffness_study::ManoeuvreProfile> manoeuvres{
        stiffness_study::pseudoRandomSteer(truth, 15.0, 1.0, 0.05, 1.5, 60.0, 3),
        stiffness_study::sineSteer(truth, 15.0, 1.5, 0.3, 4)};
    stiffness_study::SensorConfig sensors;
    sensors.rollGradient = 0.0;
    sensors.seed = 1000;
    const auto segments = simulateSegments(truth, manoeuvres, sensors);

    truck_model::PredictionErrorConfig config;
    const truck_model::MultiStepProblem problem(geometry, segments, config, {}, 0.25);
    // 20 Hz: 2 s settling, 2 s horizon, a window every 0.5 s.
    require(problem.windows() > 140 && problem.windows() < 160, "multi-step window count");

    const auto exact = truck_model::coordinatesFromStiffness(loads, truthStiffness);
    auto shifted = exact;
    shifted.slipLevel *= 1.1;
    const auto atExact = problem.evaluate(exact);
    const auto atShifted = problem.evaluate(shifted);
    require(atExact.valid && atShifted.valid && atExact.cost < atShifted.cost,
            "multi-step criterion is smaller at the truth");
    auto inadmissible = exact;
    inadmissible.slipLevel = 0.5 * exact.articulationGradient;
    require(!problem.evaluate(inadmissible).valid, "inadmissible coordinates are rejected");

    auto start = truthStiffness;
    start.tractorFront *= 1.15;
    start.tractorRear *= 0.85;
    start.semitrailer *= 1.15;
    const auto startCoordinates = truck_model::coordinatesFromStiffness(loads, start);
    const std::vector<double> theta0{startCoordinates.understeerGradient,
                                     startCoordinates.articulationGradient,
                                     startCoordinates.slipLevel};
    truck_model::DenseMatrix weak(3, 3);
    for (std::size_t i = 0; i < 3; ++i) {
        weak(i, i) = 1.0e-6 / (0.02 * 0.02);
    }
    truck_model::ScoringOptions options;
    options.scale = {1.0e-3, 1.0e-3, 1.0e-3};
    const truck_model::ResidualFunction residuals = [&](const std::vector<double>& t) {
        return problem.evaluate({t[0], t[1], t[2]}, true);
    };
    const auto solved = truck_model::fisherScoring(residuals, theta0, theta0, weak, options);
    require(solved.converged, "multi-step scoring must converge on exact data");
    const auto estimate = truck_model::stiffnessFromCoordinates(
        loads, {solved.parameters[0], solved.parameters[1], solved.parameters[2]});
    expectRelative(estimate.tractorFront, truthStiffness.tractorFront, 0.02, "MS C1f");
    expectRelative(estimate.tractorRear, truthStiffness.tractorRear, 0.02, "MS C1r");
    expectRelative(estimate.semitrailer, truthStiffness.semitrailer, 0.04, "MS C2r");
}

// The exact-model campaign of the chapter 6 tests: linear truth (structurally
// the (K27) model), 15 m/s staircase, pseudo-random and sine steer, 20 Hz.
struct ExactCampaign {
    truck_model::Parameters geometry{};
    truck_model::CorneringStiffness truth{};
    stiffness_study::SensorConfig sensors{};
    std::vector<truck_model::IdentificationSegment> segments;
};

const ExactCampaign& exactCampaign() {
    static const ExactCampaign campaign = [] {
        ExactCampaign c;
        c.geometry = repoParameters();
        const stiffness_study::TruthVehicle truth(linearTruthConfig(c.geometry));
        c.truth = truth.linearizedStiffness();
        const std::vector<stiffness_study::ManoeuvreProfile> manoeuvres{
            stiffness_study::quasiSteadyStaircase(truth, 15.0, {0.5, 1.0, 1.5}, 4.0, 3.0),
            stiffness_study::pseudoRandomSteer(truth, 15.0, 1.0, 0.05, 1.5, 60.0, 3),
            stiffness_study::sineSteer(truth, 15.0, 1.5, 0.3, 4)};
        c.sensors.seed = 2000;
        c.segments = simulateSegments(truth, manoeuvres, c.sensors);
        return c;
    }();
    return campaign;
}

truck_model::DirectCalibrationConfig directConfigFor(const stiffness_study::SensorConfig& sensors) {
    truck_model::DirectCalibrationConfig config;
    config.yawRateNoiseStd = sensors.yawRateNoiseStd;
    config.accelerationNoiseStd = sensors.accelerationNoiseStd;
    config.lidarNoiseStd = sensors.lidarNoiseStd;
    config.lidarDelayJitterStd =
        (sensors.lidarDelayMaximum - sensors.lidarDelayMinimum) / std::sqrt(12.0);
    return config;
}

// Chapter 6 (recommended scheme) on an (almost) exact (K27) vehicle: the direct
// swarm over theta = [ln C1f, ln C1r, ln C2r] with the known mean lidar delay
// recovers the stiffnesses, the lead-in offsets and the accelerometer scale,
// with no prior; the per-segment diagnostics show straight lead-ins and
// residuals near 1.
void testDirectCalibrationRecoversExactModel() {
    const auto& campaign = exactCampaign();
    const auto& geometry = campaign.geometry;
    const auto& truthStiffness = campaign.truth;
    const auto& sensors = campaign.sensors;
    const auto& segments = campaign.segments;
    auto config = directConfigFor(sensors);
    config.swarm.particles = 24;
    config.swarm.iterations = 100;

    auto rejected = config;
    rejected.leadIn = 0.5;  // shorter than the delay search range
    bool threw = false;
    try {
        (void)truck_model::calibrateCorneringStiffnessDirect(geometry, segments, rejected);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    require(threw, "a lead-in shorter than the maximum delay is rejected");

    const auto result = truck_model::calibrateCorneringStiffnessDirect(geometry, segments, config);
    expectRelative(result.stiffness.tractorFront, truthStiffness.tractorFront, 0.02, "direct C1f");
    expectRelative(result.stiffness.tractorRear, truthStiffness.tractorRear, 0.02, "direct C1r");
    expectRelative(result.stiffness.semitrailer, truthStiffness.semitrailer, 0.04, "direct C2r");
    require(result.lidarDelay == config.lidarDelay && result.lidarDelayStd == 0.0,
            "the known lidar delay is used, not searched");
    expectAbsolute(result.offsets.steering, sensors.steeringOffset, 0.02 * kDeg,
                   "steering offset from the lead-ins");
    expectAbsolute(result.offsets.yawRate, sensors.yawRateBias, 0.02 * kDeg,
                   "gyro bias from the lead-ins");
    expectAbsolute(result.offsets.lidar, sensors.lidarOffset, 0.1 * kDeg,
                   "lidar offset from the lead-ins");
    expectRelative(result.accelerometerScale, 1.0 + 9.81 * sensors.rollGradient, 0.01,
                   "accelerometer scale in closed form");
    for (std::size_t c = 0; c < 3; ++c) {
        require(result.normalizedResidual[c] > 0.7 && result.normalizedResidual[c] < 1.5,
                "normalized residuals near 1 on an exact model");
        require(std::isfinite(result.relativeStd[c]) && result.relativeStd[c] < 0.05,
                "Gauss-Newton standard deviations are available");
    }
    require(result.segments.size() == segments.size(), "one diagnostics entry per segment");
    for (const auto& segment : result.segments) {
        require(std::abs(segment.leadInSteering) < 0.01 * kDeg &&
                    std::abs(segment.leadInYawRate) < 0.05 * kDeg,
                "straight lead-ins show no steering and no turning");
        for (std::size_t c = 0; c < 3; ++c) {
            require(segment.normalizedResidual[c] > 0.6 && segment.normalizedResidual[c] < 1.6,
                    "per-segment normalized residuals near 1 on an exact model");
        }
    }
}

// Section 6.6 (S33a): from the optimum of a deliberately short swarm the
// Levenberg-Marquardt steps lower J and land on the bottom of the valley; run
// with the optional delay search, which it also recovers.
void testDirectRefinementFinishesDescent() {
    const auto& campaign = exactCampaign();
    auto config = directConfigFor(campaign.sensors);
    config.swarm.particles = 8;
    config.swarm.iterations = 12;
    config.estimateLidarDelay = true;
    const auto result =
        truck_model::calibrateCorneringStiffnessDirect(campaign.geometry, campaign.segments, config);
    require(result.refinementSteps > 0, "the refinement takes steps");
    require(result.cost < result.swarmCost - 1.0, "the refinement lowers J");
    expectRelative(result.stiffness.tractorFront, campaign.truth.tractorFront, 0.02,
                   "refined C1f");
    expectRelative(result.stiffness.tractorRear, campaign.truth.tractorRear, 0.02, "refined C1r");
    expectRelative(result.stiffness.semitrailer, campaign.truth.semitrailer, 0.04, "refined C2r");
    expectAbsolute(result.lidarDelay, 0.25, 0.03, "refined lidar delay");
}

// Section 6.3: a candidate whose (K27) model is unstable at a speed of the
// data, i.e. above its critical speed (S15) where det A_p <= 0, is rejected.
void testDirectCalibrationRejectsUnstableCandidates() {
    const auto geometry = repoParameters();  // critical speed 17.55 m/s
    const stiffness_study::TruthVehicle truth(linearTruthConfig(geometry));
    stiffness_study::SensorConfig sensors;
    sensors.seed = 2100;
    const auto segments =
        simulateSegments(truth, {stiffness_study::sineSteer(truth, 20.0, 1.0, 0.3, 2)}, sensors);
    const truck_model::OutputErrorProblem problem(geometry, segments, directConfigFor(sensors));
    require(truck_model::criticalSpeed(geometry) < 20.0, "repo stiffness is unstable at 20 m/s");
    require(!problem.evaluate(truck_model::stiffnessOf(geometry), 0.25).valid,
            "a candidate above its critical speed is not admissible");
    require(problem.evaluate(truth.linearizedStiffness(), 0.25).valid,
            "the stable truth stiffness is admissible");
}

// Section 6.6: with a large constant in the cost (as sum ln S in -2 ln L) a
// relative stall test stops the swarm far from the minimum; the absolute one
// keeps going until the improvements are really small.
void testSwarmAbsoluteStallIgnoresCostConstants() {
    const auto cost = [](const std::vector<double>& x) {
        double sum = 4.0e5;
        for (const double v : x) {
            sum += 1.0e3 * v * v;
        }
        return sum;
    };
    const std::vector<double> lower(4, -1.0);
    const std::vector<double> upper(4, 1.0);
    truck_model::SwarmOptions relative;
    relative.particles = 16;
    relative.iterations = 400;
    relative.stallIterations = 10;
    relative.stallTolerance = 1.0e-6;  // 0.4 in absolute terms here
    auto absolute = relative;
    absolute.absoluteStall = true;
    absolute.stallTolerance = 1.0e-4;
    const auto early = truck_model::particleSwarm(cost, lower, upper, relative);
    const auto late = truck_model::particleSwarm(cost, lower, upper, absolute);
    if (!(late.bestCost - 4.0e5 < 0.25 * (early.bestCost - 4.0e5))) {
        std::cerr << "relative stop after " << early.iterations << " iterations at "
                  << early.bestCost - 4.0e5 << ", absolute after " << late.iterations
                  << " at " << late.bestCost - 4.0e5 << "\n";
    }
    require(late.iterations > early.iterations, "the absolute criterion runs longer");
    require(late.bestCost - 4.0e5 < 0.25 * (early.bestCost - 4.0e5),
            "the absolute criterion gets much closer to the minimum");
}

// Appendix D: the standalone class gives the library's criterion and estimate
// on the same data, here the full truth vehicle with its three-axle group.
void testStandaloneIdentifierMatchesLibrary() {
    const auto geometry = stiffness_study::studyGeometry(18000.0);
    const stiffness_study::TruthVehicle truth(stiffness_study::defaultTruthVehicle(geometry));
    const std::vector<stiffness_study::ManoeuvreProfile> manoeuvres{
        stiffness_study::quasiSteadyStaircase(truth, 15.0, {0.5, 1.0, 1.5}, 4.0, 3.0),
        stiffness_study::pseudoRandomSteer(truth, 15.0, 1.0, 0.05, 1.5, 40.0, 5),
        stiffness_study::sineSteer(truth, 15.0, 1.5, 0.3, 4)};
    stiffness_study::SensorConfig sensors;
    sensors.seed = 2200;
    const auto segments = simulateSegments(truth, manoeuvres, sensors);
    const auto config = directConfigFor(sensors);
    const auto library = truck_model::calibrateCorneringStiffnessDirect(geometry, segments, config);

    const csi::Vehicle vehicle{geometry.m1, geometry.iz1, geometry.a1, geometry.b1, geometry.d1,
                               geometry.m2, geometry.iz2, geometry.a2, geometry.b2,
                               geometry.tractorRearGroupRadius, geometry.semitrailerGroupRadius};
    csi::Config standaloneConfig;
    standaloneConfig.yawRateNoiseStd = config.yawRateNoiseStd;
    standaloneConfig.accelerationNoiseStd = config.accelerationNoiseStd;
    standaloneConfig.lidarNoiseStd = config.lidarNoiseStd;
    standaloneConfig.lidarDelayJitterStd = config.lidarDelayJitterStd;
    std::vector<csi::Segment> data;
    for (const auto& segment : segments) {
        csi::Segment out;
        for (const auto& s : segment.samples) {
            out.samples.push_back({s.time, s.steering, s.tractorYawRate, s.lateralAcceleration,
                                   s.speed});
        }
        for (const auto& p : segment.lidar) {
            out.lidar.push_back({p.arrivalTime, p.articulation});
        }
        data.push_back(out);
    }
    const csi::CorneringStiffnessIdentifier identifier(vehicle, standaloneConfig);
    const csi::Stiffness atLibrary{library.stiffness.tractorFront, library.stiffness.tractorRear,
                                   library.stiffness.semitrailer};
    const double libraryCost = truck_model::OutputErrorProblem(geometry, segments, config)
                                   .evaluate(library.stiffness, library.lidarDelay)
                                   .cost;
    expectRelative(identifier.criterion(data, atLibrary, library.lidarDelay), libraryCost, 1.0e-12,
                   "standalone criterion equals the library's");
    const auto r = identifier.identify(data);
    require(r.ok, "standalone identification succeeds: " + r.message);
    expectRelative(r.stiffness.tractorFront, library.stiffness.tractorFront, 1.0e-9,
                   "standalone C1f");
    expectRelative(r.stiffness.tractorRear, library.stiffness.tractorRear, 1.0e-9, "standalone C1r");
    expectRelative(r.stiffness.semitrailer, library.stiffness.semitrailer, 1.0e-9,
                   "standalone C2r");
    expectAbsolute(r.lidarDelay, library.lidarDelay, 1.0e-9, "standalone lidar delay");
    expectRelative(r.relativeStd[2], library.relativeStd[2], 1.0e-6, "standalone 1 sigma of C2r");
    expectRelative(r.accelerometerScale, library.accelerometerScale, 1.0e-9,
                   "standalone accelerometer scale");
    require(r.evaluations == library.evaluations && r.iterations == library.iterations,
            "standalone swarm takes the library's path");
}

// Section 6.6: the swarm finds the global minimum past a deceptive local one and
// is reproducible for a given seed.
void testParticleSwarmFindsGlobalMinimum() {
    const std::vector<double> a{1.0, -2.0, 0.5};
    const std::vector<double> b{-2.0, 2.0, -1.0};
    const auto cost = [&](const std::vector<double>& x) {
        double da = 0.0;
        double db = 0.0;
        for (std::size_t i = 0; i < 3; ++i) {
            da += (x[i] - a[i]) * (x[i] - a[i]);
            db += (x[i] - b[i]) * (x[i] - b[i]);
        }
        return std::min(da, db + 0.5);
    };
    const std::vector<double> lower{-4.0, -4.0, -4.0};
    const std::vector<double> upper{4.0, 4.0, 4.0};
    truck_model::SwarmOptions options;
    options.particles = 20;
    options.iterations = 200;
    options.stallIterations = 200;
    const std::vector<double> seed{-2.0, 2.0, -1.0};  // start in the local basin
    const auto first = truck_model::particleSwarm(cost, lower, upper, options, &seed);
    const auto second = truck_model::particleSwarm(cost, lower, upper, options, &seed);
    if (!(first.bestCost < 1.0e-6)) {
        std::cerr << "swarm best cost " << first.bestCost << " at " << first.best[0] << ", "
                  << first.best[1] << ", " << first.best[2] << " after " << first.iterations
                  << " iterations\n";
    }
    require(first.bestCost < 1.0e-6, "swarm must reach the global minimum");
    for (std::size_t i = 0; i < 3; ++i) {
        expectAbsolute(first.best[i], a[i], 1.0e-3, "swarm minimizer");
        require(first.best[i] == second.best[i], "swarm must be deterministic");
    }
}

// (B33)-(B36b) on a nonlinear least-squares toy: y = a exp(-b t).
void testFisherScoringFitsExponential() {
    truck_model::DeterministicRandom random(5);
    std::vector<double> t(60);
    std::vector<double> y(60);
    for (std::size_t i = 0; i < t.size(); ++i) {
        t[i] = 0.1 * static_cast<double>(i);
        y[i] = 2.0 * std::exp(-0.7 * t[i]) + 0.01 * random.normal();
    }
    const truck_model::ResidualFunction residuals = [&](const std::vector<double>& theta) {
        truck_model::PredictionErrorEvaluation e;
        e.valid = true;
        e.innovations.resize(t.size());
        e.variances.assign(t.size(), 1.0e-4);
        e.cost = 0.0;
        for (std::size_t i = 0; i < t.size(); ++i) {
            e.innovations[i] = y[i] - theta[0] * std::exp(-theta[1] * t[i]);
            e.cost += e.innovations[i] * e.innovations[i] / 1.0e-4 + std::log(1.0e-4);
        }
        e.measurements = t.size();
        return e;
    };
    truck_model::DenseMatrix weak(2, 2);
    weak(0, 0) = 1.0e-8;
    weak(1, 1) = 1.0e-8;
    truck_model::ScoringOptions options;
    options.scale = {1.0, 1.0};
    options.maximumIterations = 50;
    const auto solved =
        truck_model::fisherScoring(residuals, {1.0, 0.3}, {1.0, 0.3}, weak, options);
    expectRelative(solved.parameters[0], 2.0, 0.01, "exponential amplitude");
    expectRelative(solved.parameters[1], 0.7, 0.01, "exponential rate");
}

// Chapter 9: the adapter fuses the regression with the calibration, moves
// at most maximumRelativeStep per publication and stays put on transients.
void testOnlineAdapterConvergesWithinLimits() {
    const auto geometry = repoParameters();
    const stiffness_study::TruthVehicle truth(linearTruthConfig(geometry));
    const auto loads = truck_model::staticAxleLoads(geometry);
    const auto expected = truck_model::coordinatesFromStiffness(loads, truth.linearizedStiffness());
    auto calibrated = expected;
    calibrated.understeerGradient += 0.2 * kDeg;
    calibrated.articulationGradient -= 0.15 * kDeg;
    truck_model::Matrix<3, 3> covariance{};
    covariance[0][0] = std::pow(0.3 * kDeg, 2);
    covariance[1][1] = std::pow(0.3 * kDeg, 2);
    covariance[2][2] = std::pow(0.2 * expected.slipLevel, 2);

    truck_model::OnlineAdapterConfig config;
    config.gradient.forgettingTime = 600.0;
    config.gradient.accelerometerScale =
        1.0 + truck_model::kStiffnessGravity * stiffness_study::SensorConfig{}.rollGradient;
    config.gradient.accelerometerBias = stiffness_study::SensorConfig{}.accelerationBias;
    truck_model::OnlineCorneringStiffnessAdapter adapter(geometry, calibrated, covariance, config);

    stiffness_study::SensorConfig sensors;
    // Transients only: after the initial publication nothing may change.
    const auto transient = stiffness_study::simulateRun(
        truth, stiffness_study::pseudoRandomSteer(truth, 15.0, 1.0, 0.3, 1.5, 40.0, 9), sensors);
    std::size_t publications = 0;
    for (const auto& s : transient.segment.samples) {
        adapter.addSample(s);
        if (adapter.poll(s.time)) {
            ++publications;
        }
    }
    require(publications == 1, "only the initial load publication on transients");

    double offset = transient.segment.samples.back().time + 0.05;
    auto previous = adapter.status().stiffness;
    for (int repetition = 0; repetition < 3; ++repetition) {
        ++sensors.seed;
        const auto run = stiffness_study::simulateRun(
            truth, stiffness_study::quasiSteadyStaircase(truth, 15.0, {0.5, 1.0, 1.5, 2.0}, 6.0, 3.0),
            sensors);
        std::size_t next = 0;
        for (const auto& sample : run.segment.samples) {
            auto shifted = sample;
            shifted.time += offset;
            adapter.addSample(shifted);
            while (next < run.segment.lidar.size() &&
                   run.segment.lidar[next].arrivalTime <= sample.time) {
                auto packet = run.segment.lidar[next++];
                packet.arrivalTime += offset;
                adapter.addLidar(packet);
            }
            if (const auto update = adapter.poll(shifted.time)) {
                const auto step = [](double a, double b) { return std::abs(a - b) / b; };
                require(step(update->stiffness.tractorFront, previous.tractorFront) <= 0.05 + 1.0e-9 &&
                            step(update->stiffness.tractorRear, previous.tractorRear) <= 0.05 + 1.0e-9 &&
                            step(update->stiffness.semitrailer, previous.semitrailer) <= 0.05 + 1.0e-9,
                        "publication step must respect maximumRelativeStep");
                previous = update->stiffness;
            }
        }
        offset += run.segment.samples.back().time + 0.05;
    }
    const auto& status = adapter.status();
    expectAbsolute(status.coordinates.understeerGradient, expected.understeerGradient,
                   0.04 * kDeg, "online K1 converges to the truth");
    expectAbsolute(status.coordinates.articulationGradient, expected.articulationGradient,
                   0.04 * kDeg, "online K2 converges to the truth");
}

stiffness_study::TruthVehicleConfig linearTractorConfig(const truck_model::Parameters& geometry) {
    auto config = linearTruthConfig(geometry);
    config.semitrailer.clear();
    return config;
}

// Section 9.2: the tractor running alone. Its static loads add up to m1 g, its
// prior coordinates are those of its prior stiffnesses, and a linear truth
// without the semitrailer follows buildTractorModel.
void testTractorModelMatchesLinearTruth() {
    const auto geometry = repoParameters();
    const auto loads = truck_model::tractorOnlyAxleLoads(geometry);
    expectRelative(loads.tractorFront + loads.tractorRear,
                   geometry.m1 * truck_model::kStiffnessGravity, 1.0e-12,
                   "tractor-only axle loads add up to m1 g");
    require(loads.semitrailer == 0.0, "no semitrailer load without a semitrailer");
    const auto prior = truck_model::buildTractorOnlyPrior(geometry);
    expectRelative(prior.coordinates.slipLevel,
                   loads.tractorRear / (truck_model::kStiffnessGravity * prior.stiffness.tractorRear),
                   1.0e-12, "tractor-only prior slip level is D1r");
    expectRelative(prior.coordinates.understeerGradient + prior.coordinates.slipLevel,
                   loads.tractorFront / (truck_model::kStiffnessGravity * prior.stiffness.tractorFront),
                   1.0e-12, "tractor-only prior K1 + l is D1f");

    const stiffness_study::TruthVehicle truth(linearTractorConfig(geometry));
    require(truth.tractorOnly(), "an empty semitrailer group is the tractor alone");
    const double speed = 15.0;
    const auto manoeuvre = stiffness_study::sineSteer(truth, speed, 0.05, 0.4, 3);
    const auto profile = manoeuvre.profile();
    const auto tractor = truck_model::buildTractorModel(truth.equivalentParameters(speed));
    // Embedded in the four-state structure for the exact zero-order hold.
    truck_model::DynamicLinearModel embedded;
    for (std::size_t i = 0; i < 2; ++i) {
        embedded.a[i][0] = tractor.a[i][0];
        embedded.a[i][1] = tractor.a[i][1];
        embedded.b[i] = tractor.b[i];
    }
    const double h = 0.002;
    const auto zoh = truck_model::discretizeZeroOrderHold(embedded, h);
    auto state = truth.initialState();
    truck_model::Vector<4> x{};
    double errorR1 = 0.0;
    double normR1 = 0.0;
    double errorVy = 0.0;
    double normVy = 0.0;
    const auto steps = static_cast<std::size_t>(manoeuvre.duration() / h);
    for (std::size_t i = 0; i < steps; ++i) {
        const double t = static_cast<double>(i) * h;
        const double delta = profile(t + 0.5 * h).steering;
        truth.step(state, t, h, profile);
        auto next = truck_model::multiply(zoh.a, x);
        for (std::size_t k = 0; k < 4; ++k) {
            next[k] += zoh.b[k] * delta;
        }
        x = next;
        errorR1 += (state.tractorYawRate - x[1]) * (state.tractorYawRate - x[1]);
        normR1 += x[1] * x[1];
        errorVy += (state.lateralVelocity - x[0]) * (state.lateralVelocity - x[0]);
        normVy += x[0] * x[0];
    }
    const double relativeR1 = std::sqrt(errorR1 / normR1);
    const double relativeVy = std::sqrt(errorVy / normVy);
    if (!(relativeR1 < 0.01) || !(relativeVy < 0.02) || state.articulation != 0.0) {
        std::cerr << "tractor truth vs model relative RMS: r1 " << relativeR1 << ", vy "
                  << relativeVy << ", articulation " << state.articulation << '\n';
        std::exit(EXIT_FAILURE);
    }
}

// Section 9.4: the tractor-alone window criterion on an (almost) exact
// tractor; scoring from a 15 % off start recovers C1f and C1r to 2 % and the
// innovations are consistent with the noise model.
void testTractorPredictionErrorRecoversExactModel() {
    const auto geometry = repoParameters();
    const stiffness_study::TruthVehicle truth(linearTractorConfig(geometry));
    const auto loads = truck_model::tractorOnlyAxleLoads(geometry);
    const auto truthStiffness = truth.linearizedStiffness();
    const std::vector<stiffness_study::ManoeuvreProfile> manoeuvres{
        stiffness_study::pseudoRandomSteer(truth, 15.0, 1.0, 0.05, 1.5, 60.0, 3),
        stiffness_study::sineSteer(truth, 15.0, 1.5, 0.3, 4)};
    stiffness_study::SensorConfig sensors;
    sensors.rollGradient = 0.0;
    sensors.seed = 1000;
    const auto segments = simulateSegments(truth, manoeuvres, sensors);
    for (const auto& segment : segments) {
        require(segment.lidar.empty(), "no lidar without a semitrailer");
    }

    truck_model::PredictionErrorConfig config;
    config.lateralVelocityDensity = 1.0e-4;
    config.yawRateDensity = 1.0e-6;
    config.disturbanceDensity = 1.0e-4;
    const truck_model::TractorPredictionErrorProblem problem(geometry, segments, config);
    require(problem.residualSlots() == 2 * (segments[0].samples.size() + segments[1].samples.size()),
            "two residual slots per sample");

    const double g = truck_model::kStiffnessGravity;
    const double front = loads.tractorFront / (g * 1.15 * truthStiffness.tractorFront);
    const double rear = loads.tractorRear / (g * 0.85 * truthStiffness.tractorRear);
    const std::vector<double> theta0{front - rear, rear};
    truck_model::DenseMatrix weak(2, 2);
    weak(0, 0) = 1.0e-6 / (0.02 * 0.02);
    weak(1, 1) = 1.0e-6 / (0.02 * 0.02);
    truck_model::ScoringOptions options;
    options.scale = {1.0e-3, 1.0e-3};
    const truck_model::ResidualFunction residuals = [&](const std::vector<double>& t) {
        return problem.evaluate({t[0], 0.0, t[1]}, true);
    };
    const auto solved = truck_model::fisherScoring(residuals, theta0, theta0, weak, options);
    require(solved.converged, "tractor scoring must converge on exact data");
    expectRelative(loads.tractorFront / (g * (solved.parameters[0] + solved.parameters[1])),
                   truthStiffness.tractorFront, 0.02, "tractor PEM C1f");
    expectRelative(loads.tractorRear / (g * solved.parameters[1]), truthStiffness.tractorRear,
                   0.02, "tractor PEM C1r");
    const auto atSolution = problem.evaluate({solved.parameters[0], 0.0, solved.parameters[1]});
    const double normalized =
        atSolution.sumSquares / static_cast<double>(atSolution.measurements);
    require(normalized > 0.8 && normalized < 1.3,
            "tractor innovations must be consistent with the noise model");
}

stiffness_study::SensorConfig productionSensors(std::uint64_t seed) {
    stiffness_study::SensorConfig sensors;
    sensors.samplePeriod = 0.05;
    sensors.seed = seed;
    return sensors;
}

// Online settings of sections 9.8 and 9.9 without any offline calibration: nominal
// accelerometer, nominal lidar delay, standstill gyro bias, public road.
truck_model::OnlineIdentifierConfig onlineConfigFor(const stiffness_study::SensorConfig& sensors) {
    const double gyroBias = stiffness_study::standstillGyroBias(sensors);
    truck_model::OnlineIdentifierConfig config;
    config.gradient.yawRateBias = gyroBias;
    config.lidarDelay = 0.25;
    config.prediction.disturbanceDensity = 2.0e-3;
    config.prediction.lidarNoiseStd = sensors.lidarNoiseStd;
    config.prediction.lidarDelayJitterStd = 0.3 / std::sqrt(12.0);
    config.prediction.initialOffsets[1] = gyroBias;
    config.prediction.yawRateBiasStd = 0.02 * kDeg;
    return config;
}

// Feeds one simulated drive, its clock shifted by `offset`, polling at every
// sample; returns the number of publications.
template <typename Identifier>
std::size_t feed(Identifier& identifier, const stiffness_study::SimulatedRun& run, double offset) {
    std::size_t publications = 0;
    std::size_t next = 0;
    for (const auto& raw : run.segment.samples) {
        auto sample = raw;
        sample.time += offset;
        identifier.addSample(sample);
        while (next < run.segment.lidar.size() &&
               run.segment.lidar[next].arrivalTime <= raw.time) {
            auto packet = run.segment.lidar[next++];
            packet.arrivalTime += offset;
            identifier.addLidar(packet);
        }
        if (identifier.poll(sample.time)) {
            ++publications;
        }
    }
    return publications;
}

// Section 9.1: coupled with a fixed payload, the identifier is the online
// adapter started from the prior: every poll publishes the same stiffness.
void testOnlineIdentifierMatchesAdapterWhenCoupled() {
    const auto geometry = stiffness_study::studyGeometry(30000.0);
    const stiffness_study::TruthVehicle truth(stiffness_study::defaultTruthVehicle(geometry));
    const auto sensors = productionSensors(9000);
    const auto drive = stiffness_study::simulateRun(
        truth, stiffness_study::highwayDrive(truth, 300.0, 99), sensors);
    const auto identifierConfig = onlineConfigFor(sensors);
    truck_model::OnlineAdapterConfig adapterConfig;
    adapterConfig.gradient = identifierConfig.gradient;
    adapterConfig.lidarDelay = identifierConfig.lidarDelay;
    adapterConfig.windowEnabled = true;
    adapterConfig.prediction = identifierConfig.prediction;
    const auto prior = truck_model::buildStiffnessPrior(geometry);
    truck_model::OnlineCorneringStiffnessAdapter adapter(
        geometry, prior.coordinates, prior.coordinateCovariance, adapterConfig);
    truck_model::OnlineStiffnessIdentifier identifier(
        geometry, truck_model::VehicleConfiguration::semitrailer, identifierConfig);
    std::size_t next = 0;
    std::size_t mismatches = 0;
    std::size_t publications = 0;
    for (const auto& sample : drive.segment.samples) {
        adapter.addSample(sample);
        identifier.addSample(sample);
        while (next < drive.segment.lidar.size() &&
               drive.segment.lidar[next].arrivalTime <= sample.time) {
            adapter.addLidar(drive.segment.lidar[next]);
            identifier.addLidar(drive.segment.lidar[next++]);
        }
        const auto a = adapter.poll(sample.time);
        const auto b = identifier.poll(sample.time);
        publications += b ? 1 : 0;
        const bool same =
            a.has_value() == b.has_value() &&
            (!a || (a->stiffness.tractorFront == b->stiffness.tractorFront &&
                    a->stiffness.tractorRear == b->stiffness.tractorRear &&
                    a->stiffness.semitrailer == b->stiffness.semitrailer));
        mismatches += same ? 0 : 1;
    }
    require(mismatches == 0, "coupled identifier must publish what the adapter publishes");
    require(publications >= 2 && identifier.status().windowSolves > 0,
            "the comparison must cover publications and window solves");
}

// Section 9.9: the tractor alone on a 20 min highway drive, started from the
// tyre-data prior without any offline calibration, ends within 5 % and
// predicts 2 s ahead as well as the true stiffnesses do.
void testOnlineIdentifierTractorAlone() {
    const auto geometry = stiffness_study::studyGeometry(18000.0);
    const stiffness_study::TruthVehicle truth(stiffness_study::defaultTruthTractor(geometry));
    const auto truthStiffness = truth.linearizedStiffness();
    const auto sensors = productionSensors(100);
    const auto drive = stiffness_study::simulateRun(
        truth, stiffness_study::highwayDrive(truth, 1200.0, 107), sensors);
    truck_model::OnlineStiffnessIdentifier identifier(
        geometry, truck_model::VehicleConfiguration::tractorOnly, onlineConfigFor(sensors));
    require(feed(identifier, drive, 0.0) >= 2, "the tractor alone publishes updates");
    const auto& status = identifier.status();
    require(status.configuration == truck_model::VehicleConfiguration::tractorOnly &&
                status.stiffness.semitrailer == 0.0 && status.windowAccepted > 0,
            "tractor alone: no C2r, accepted window solves");
    expectRelative(status.stiffness.tractorFront, truthStiffness.tractorFront, 0.05,
                   "online C1f of the tractor alone");
    expectRelative(status.stiffness.tractorRear, truthStiffness.tractorRear, 0.05,
                   "online C1r of the tractor alone");
    const auto estimate = identifier.parameters();
    require(estimate.m2 == 0.0 && estimate.c2r == 0.0, "tractor-alone parameters carry no semitrailer");
    auto validationSensors = sensors;
    validationSensors.samplePeriod = 0.02;
    validationSensors.seed = 5100;
    const auto validation = stiffness_study::validationCampaign(truth, validationSensors, false);
    const auto online = stiffness_study::predictionErrors(validation.runs, estimate, 2.0, 0.5);
    const auto floor = stiffness_study::predictionErrors(
        validation.runs, truth.equivalentParameters(15.0), 2.0, 0.5);
    require(online.lateral.back() <= 1.25 * floor.lateral.back(),
            "tractor-alone 2 s lateral prediction near that of the true stiffnesses");
}

// Section 9.6: alone, coupled with a payload estimate, alone again. The
// coupled stretch converges; uncoupling restarts the tractor from its last
// estimate alone (same loads, so exactly); the memory survives a restart.
void testOnlineIdentifierRemembersAcrossCoupling() {
    const auto geometry = stiffness_study::studyGeometry(18000.0);
    const stiffness_study::TruthVehicle alone(stiffness_study::defaultTruthTractor(geometry));
    const stiffness_study::TruthVehicle coupled(stiffness_study::defaultTruthVehicle(geometry));
    const auto sensors = productionSensors(300);
    auto config = onlineConfigFor(sensors);
    const auto first = stiffness_study::simulateRun(
        alone, stiffness_study::highwayDrive(alone, 300.0, 201), productionSensors(200));
    const auto loaded = stiffness_study::simulateRun(
        coupled, stiffness_study::highwayDrive(coupled, 1200.0, 307), sensors);

    truck_model::OnlineStiffnessIdentifier identifier(
        geometry, truck_model::VehicleConfiguration::tractorOnly, config);
    feed(identifier, first, 0.0);
    const auto aloneMemory = identifier.memory().tractorOnly;
    require(aloneMemory.valid, "the tractor-alone estimate is remembered");

    identifier.setConfiguration(truck_model::VehicleConfiguration::semitrailer);
    const auto prior = truck_model::buildStiffnessPrior(geometry, config.prior);
    expectRelative(identifier.status().stiffness.semitrailer, prior.stiffness.semitrailer, 1.0e-12,
                   "a coupled semitrailer starts from the prior");
    double offset = first.segment.samples.back().time + 60.0;
    // Total-mass estimate: 10 % high when it arrives, settling to 2 % high.
    std::size_t next = 0;
    double nextMass = 30.0;
    for (const auto& raw : loaded.segment.samples) {
        auto sample = raw;
        sample.time += offset;
        identifier.addSample(sample);
        while (next < loaded.segment.lidar.size() &&
               loaded.segment.lidar[next].arrivalTime <= raw.time) {
            auto packet = loaded.segment.lidar[next++];
            packet.arrivalTime += offset;
            identifier.addLidar(packet);
        }
        if (raw.time >= nextMass) {
            const double bias = 0.02 + 0.08 * std::exp(-(raw.time - 30.0) / 60.0);
            identifier.setTotalMass((geometry.m1 + geometry.m2) * (1.0 + bias));
            nextMass += 1.0;
        }
        identifier.poll(sample.time);
    }
    const auto& status = identifier.status();
    require(status.payloadChanges >= 1, "the payload estimate is applied");
    expectRelative(status.semitrailerMass,
                   (geometry.m1 + geometry.m2) * 1.02 - geometry.m1, 0.1,
                   "applied semitrailer mass follows the estimate");
    const auto truthStiffness = coupled.linearizedStiffness();
    expectRelative(status.stiffness.tractorFront, truthStiffness.tractorFront, 0.08, "coupled C1f");
    expectRelative(status.stiffness.tractorRear, truthStiffness.tractorRear, 0.08, "coupled C1r");
    expectRelative(status.stiffness.semitrailer, truthStiffness.semitrailer, 0.08, "coupled C2r");
    auto validationSensors = sensors;
    validationSensors.samplePeriod = 0.02;
    validationSensors.seed = 5300;
    const auto validation = stiffness_study::validationCampaign(coupled, validationSensors, false);
    const auto online =
        stiffness_study::predictionErrors(validation.runs, identifier.parameters(), 2.0, 0.5);
    const auto floor = stiffness_study::predictionErrors(
        validation.runs, coupled.equivalentParameters(15.0), 2.0, 0.5);
    require(online.lateral.back() <= 1.3 * floor.lateral.back() &&
                online.articulation.back() <= 1.3 * floor.articulation.back(),
            "coupled 2 s prediction near that of the true stiffnesses");

    // Uncoupling: same tractor-alone loads as before, so the start values are
    // exactly the remembered D1f, D1r.
    identifier.setConfiguration(truck_model::VehicleConfiguration::tractorOnly);
    const auto loads = truck_model::tractorOnlyAxleLoads(geometry);
    const double g = truck_model::kStiffnessGravity;
    expectRelative(identifier.status().stiffness.tractorFront,
                   loads.tractorFront / (g * aloneMemory.slip[0]), 1.0e-12,
                   "uncoupling restarts C1f from the tractor-alone memory");
    expectRelative(identifier.status().stiffness.tractorRear,
                   loads.tractorRear / (g * aloneMemory.slip[1]), 1.0e-12,
                   "uncoupling restarts C1r from the tractor-alone memory");
    require(identifier.status().configurationChanges == 2, "two coupling changes");

    // Power cycle: a new identifier with the stored memory starts coupled from
    // the coupled estimate, carried to the nominal payload.
    const auto stored = identifier.memory();
    require(stored.semitrailer.valid && stored.tractorOnly.valid, "both configurations remembered");
    truck_model::OnlineStiffnessIdentifier restarted(
        geometry, truck_model::VehicleConfiguration::semitrailer, config, stored);
    const auto before = truck_model::priorSlipPerLateralAcceleration(stored.semitrailer.loads, config.prior);
    const auto nominalLoads = truck_model::staticAxleLoads(geometry);
    const auto after = truck_model::priorSlipPerLateralAcceleration(nominalLoads, config.prior);
    expectRelative(restarted.status().stiffness.tractorRear,
                   nominalLoads.tractorRear / (g * stored.semitrailer.slip[1] * after[1] / before[1]),
                   1.0e-12, "restart carries the remembered C1r to the nominal payload");
}

// Section 9.10: the direct scheme for the tractor alone on an (almost) exact
// tractor recovers C1f and C1r, the accelerometer scale and bias, with
// residuals near 1.
void testTractorDirectCalibrationRecoversExactModel() {
    const auto geometry = repoParameters();
    const stiffness_study::TruthVehicle truth(linearTractorConfig(geometry));
    const auto truthStiffness = truth.linearizedStiffness();
    stiffness_study::SensorConfig sensors;
    sensors.seed = 2300;
    const auto segments = simulateSegments(
        truth,
        {stiffness_study::quasiSteadyStaircase(truth, 15.0, {0.5, 1.0, 1.5}, 4.0, 3.0),
         stiffness_study::pseudoRandomSteer(truth, 15.0, 1.0, 0.05, 1.5, 60.0, 3),
         stiffness_study::sineSteer(truth, 15.0, 1.5, 0.3, 4)},
        sensors);
    truck_model::DirectCalibrationConfig config;
    config.yawRateNoiseStd = sensors.yawRateNoiseStd;
    config.accelerationNoiseStd = sensors.accelerationNoiseStd;
    const auto r = truck_model::calibrateTractorStiffnessDirect(geometry, segments, config);
    expectRelative(r.stiffness.tractorFront, truthStiffness.tractorFront, 0.02, "tractor direct C1f");
    expectRelative(r.stiffness.tractorRear, truthStiffness.tractorRear, 0.02, "tractor direct C1r");
    require(r.stiffness.semitrailer == 0.0 && r.lidarDelay == 0.0, "no semitrailer, no delay");
    expectRelative(r.accelerometerScale,
                   1.0 + truck_model::kStiffnessGravity * sensors.rollGradient, 0.01,
                   "tractor direct accelerometer scale");
    expectAbsolute(r.accelerometerBias, sensors.accelerationBias, 0.01,
                   "tractor direct accelerometer bias");
    require(r.normalizedResidual[0] > 0.8 && r.normalizedResidual[0] < 1.25 &&
                r.normalizedResidual[2] > 0.8 && r.normalizedResidual[2] < 1.25 &&
                r.normalizedResidual[1] == 0.0,
            "tractor direct residuals near 1, no lidar channel");
    require(std::isfinite(r.relativeStd[0]) && r.relativeStd[0] < 0.02 &&
                std::isfinite(r.relativeStd[1]) && r.relativeStd[1] < 0.02,
            "tractor direct Gauss-Newton sigma available");
}

// Section 9.10: the periodic direct scheme publishes the prior first, cuts
// the record into straight-start segments, runs a batch once batchPeriod of
// new segments is in, and restarts on a coupling change. Flat road: the
// scheme has no road-bank term (its effect is in section 9.10).
void testPeriodicDirectIdentifierRunsBatches() {
    const auto geometry = stiffness_study::studyGeometry(18000.0);
    const stiffness_study::TruthVehicle alone(stiffness_study::defaultTruthTractor(geometry));
    const auto truthStiffness = alone.linearizedStiffness();
    const auto sensors = productionSensors(100);
    auto profile = stiffness_study::highwayDrive(alone, 900.0, 107);
    std::fill(profile.bank.begin(), profile.bank.end(), 0.0);
    const auto drive = stiffness_study::simulateRun(alone, profile, sensors);
    truck_model::PeriodicDirectConfig config;
    config.yawRateReference = stiffness_study::standstillGyroBias(sensors);
    truck_model::PeriodicDirectIdentifier identifier(
        geometry, truck_model::VehicleConfiguration::tractorOnly, config);
    const auto first = identifier.poll(0.0);
    const auto prior = truck_model::buildTractorOnlyPrior(geometry, config.prior);
    require(first && !first->fromBatch && first->stiffness.tractorRear == prior.stiffness.tractorRear,
            "the start value is the prior");
    feed(identifier, drive, 0.0);
    const auto& status = identifier.status();
    require(status.batches >= 1 && status.failedBatches == 0 && status.fromBatch,
            "a batch runs once enough segments are in");
    require(status.lastResult.segments.size() >= config.minimumSegments,
            "the batch uses the collected segments");
    // The detector keeps the lead-in mean within straightYawRateLevel of the
    // standstill bias; the diagnostics measure it from the mean of all lead-ins.
    for (const auto& segment : status.lastResult.segments) {
        expectAbsolute(segment.leadInYawRate, 0.0, 0.3 * kDeg,
                       "every segment starts with straight running (lead-in yaw rate)");
        expectAbsolute(segment.leadInSteering, 0.0, 0.3 * kDeg,
                       "every segment starts with straight running (lead-in steering)");
    }
    expectRelative(status.stiffness.tractorFront, truthStiffness.tractorFront, 0.06,
                   "periodic direct C1f of the tractor alone");
    expectRelative(status.stiffness.tractorRear, truthStiffness.tractorRear, 0.06,
                   "periodic direct C1r of the tractor alone");

    identifier.setConfiguration(truck_model::VehicleConfiguration::semitrailer);
    const auto coupledPrior = truck_model::buildStiffnessPrior(geometry, config.prior);
    const auto restarted = identifier.poll(drive.segment.samples.back().time + 60.0);
    require(restarted && !restarted->fromBatch && identifier.status().storedSegments == 0 &&
                restarted->stiffness.semitrailer == coupledPrior.stiffness.semitrailer,
            "coupling discards the segments and starts the semitrailer from the prior");
}

csi::Vehicle standaloneVehicle(const truck_model::Parameters& p) {
    return {p.m1, p.iz1, p.a1, p.b1, p.d1, p.m2, p.iz2, p.a2, p.b2,
            p.tractorRearGroupRadius, p.semitrailerGroupRadius};
}

csi::Sample standaloneSample(const truck_model::LateralSample& s) {
    return {s.time, s.steering, s.tractorYawRate, s.lateralAcceleration, s.speed};
}

std::vector<csi::Segment> standaloneSegments(
    const std::vector<truck_model::IdentificationSegment>& segments) {
    std::vector<csi::Segment> data;
    for (const auto& segment : segments) {
        csi::Segment out;
        for (const auto& s : segment.samples) {
            out.samples.push_back(standaloneSample(s));
        }
        for (const auto& p : segment.lidar) {
            out.lidar.push_back({p.arrivalTime, p.articulation});
        }
        data.push_back(out);
    }
    return data;
}

// The standalone class covers the library's defaults of the experimental
// switches only (estimateNoiseLevels, fitOutputOffsets, Huber, absolute stall).
csi::Config standaloneConfig(const truck_model::DirectCalibrationConfig& c) {
    require(!c.estimateNoiseLevels && !c.fitOutputOffsets && c.lidarHuberThreshold == 0.0 &&
                c.swarm.absoluteStall,
            "the standalone class has no experimental switches");
    csi::Config out;
    out.leadIn = c.leadIn;
    out.yawRateNoiseStd = c.yawRateNoiseStd;
    out.accelerationNoiseStd = c.accelerationNoiseStd;
    out.lidarNoiseStd = c.lidarNoiseStd;
    out.lidarDelayJitterStd = c.lidarDelayJitterStd;
    out.useAccelerometer = c.useAccelerometer;
    out.imuLeverArm = c.imuLeverArm;
    out.lidarDelay = c.lidarDelay;
    out.maximumLidarDelay = c.maximumLidarDelay;
    out.estimateLidarDelay = c.estimateLidarDelay;
    out.estimateYawRateBias = c.estimateYawRateBias;
    out.yawRateBias = c.yawRateBias;
    out.minimumCoefficient = c.minimumCoefficient;
    out.maximumCoefficient = c.maximumCoefficient;
    out.minimumSpeed = c.minimumSpeed;
    out.particles = c.swarm.particles;
    out.swarmIterations = c.swarm.iterations;
    out.stallIterations = c.swarm.stallIterations;
    out.stallTolerance = c.swarm.stallTolerance;
    out.inertia = c.swarm.inertia;
    out.cognitive = c.swarm.cognitive;
    out.social = c.swarm.social;
    out.velocityLimit = c.swarm.velocityLimit;
    out.seed = c.swarm.seed;
    out.refinementIterations = c.refinementIterations;
    return out;
}

csi::VehicleConfiguration standaloneConfiguration(truck_model::VehicleConfiguration c) {
    return c == truck_model::VehicleConfiguration::semitrailer
               ? csi::VehicleConfiguration::semitrailer
               : csi::VehicleConfiguration::tractorOnly;
}

// Appendix D: the standalone foundation of the online layer (loads, tyre prior
// with its covariance, slip ratio of (S40), coordinates, wheelbases, (S37b),
// (K27), configuration defaults) equals the library's.
void testStandaloneFoundationMatchesLibrary() {
    auto geometry = stiffness_study::studyGeometry(18000.0);
    geometry.d1 = 2.1;                       // kingpin ahead of the drive axle
    geometry.tractorRearGroupRadius = 0.66;  // tandem
    const auto v = standaloneVehicle(geometry);
    const auto close = [](double actual, double expected, const std::string& what) {
        expectRelative(actual, expected, 1.0e-12, "standalone " + what);
    };
    const auto closeLoads = [&](const csi::Vec3& mine, const truck_model::AxleLoads& library,
                                const std::string& what) {
        close(mine[0], library.tractorFront, what + " W1f");
        close(mine[1], library.tractorRear, what + " W1r");
        close(mine[2], library.semitrailer, what + " W2r");
    };
    const auto closeStiffness = [&](const csi::Stiffness& mine,
                                    const truck_model::CorneringStiffness& library,
                                    const std::string& what) {
        close(mine.tractorFront, library.tractorFront, what + " C1f");
        close(mine.tractorRear, library.tractorRear, what + " C1r");
        close(mine.semitrailer, library.semitrailer, what + " C2r");
    };
    const auto closeCoordinates = [&](const csi::Vec3& mine,
                                      const truck_model::StiffnessCoordinates& library,
                                      const std::string& what) {
        close(mine[0], library.understeerGradient, what + " K_us");
        close(mine[1], library.articulationGradient, what + " K_ar");
        close(mine[2], library.slipLevel, what + " l");
    };
    const auto loads = truck_model::staticAxleLoads(geometry);
    const auto tractorLoads = truck_model::tractorOnlyAxleLoads(geometry);
    closeLoads(csi::CorneringStiffnessIdentifier::axleLoads(v), loads, "loads (S6)");
    closeLoads(csi::CorneringStiffnessIdentifier::tractorOnlyAxleLoads(v), tractorLoads,
               "loads (S37a)");

    const truck_model::StiffnessPriorConfig libraryDefaults;
    const csi::StiffnessPriorConfig standaloneDefaults;
    const auto sameAxle = [](const csi::TyreAxleSpec& a, const truck_model::TyreAxleSpec& b) {
        return a.tyres == b.tyres && a.nominalTyreLoad == b.nominalTyreLoad &&
               a.corneringCoefficient == b.corneringCoefficient &&
               a.loadSensitivity == b.loadSensitivity;
    };
    require(sameAxle(standaloneDefaults.tractorFront, libraryDefaults.tractorFront) &&
                sameAxle(standaloneDefaults.tractorRear, libraryDefaults.tractorRear) &&
                sameAxle(standaloneDefaults.semitrailer, libraryDefaults.semitrailer) &&
                standaloneDefaults.steering.totalTrail == libraryDefaults.steering.totalTrail &&
                standaloneDefaults.steering.steeringStiffness ==
                    libraryDefaults.steering.steeringStiffness &&
                standaloneDefaults.relativeStd == libraryDefaults.relativeStd,
            "standalone prior defaults equal the library's");
    auto libraryStrong = libraryDefaults;
    auto standaloneStrong = standaloneDefaults;
    libraryStrong.tractorRear.loadSensitivity = standaloneStrong.tractorRear.loadSensitivity = -0.35;
    libraryStrong.semitrailer.corneringCoefficient =
        standaloneStrong.semitrailer.corneringCoefficient = 6.1;
    libraryStrong.steering.steeringStiffness = standaloneStrong.steering.steeringStiffness = 0.0;
    libraryStrong.relativeStd = standaloneStrong.relativeStd = 0.3;
    const std::vector<std::pair<truck_model::StiffnessPriorConfig, csi::StiffnessPriorConfig>>
        priors{{libraryDefaults, standaloneDefaults}, {libraryStrong, standaloneStrong}};
    for (const auto& [libraryConfig, standaloneConfigPrior] : priors) {
        for (const double load : {20.0e3, 49.05e3, 105.0e3}) {
            close(csi::tyreCorneringStiffness(standaloneConfigPrior.tractorRear, load / 4.0),
                  truck_model::tyreCorneringStiffness(libraryConfig.tractorRear, load / 4.0),
                  "tyre stiffness (B1)");
            close(csi::axleCorneringStiffness(standaloneConfigPrior.semitrailer, load),
                  truck_model::axleCorneringStiffness(libraryConfig.semitrailer, load),
                  "axle stiffness (B1)");
            close(csi::compliantFrontStiffness(5.7 * load, standaloneConfigPrior.steering),
                  truck_model::compliantFrontStiffness(5.7 * load, libraryConfig.steering),
                  "compliant front stiffness (B3)");
        }
        const auto library = truck_model::buildStiffnessPrior(geometry, libraryConfig);
        const auto mine = csi::buildStiffnessPrior(v, standaloneConfigPrior);
        require(mine.ok, "standalone prior: " + mine.message);
        closeLoads(mine.loads, library.loads, "prior loads");
        closeStiffness(mine.stiffness, library.stiffness, "prior");
        closeCoordinates(mine.coordinates, library.coordinates, "prior");
        const auto libraryAlone = truck_model::buildTractorOnlyPrior(geometry, libraryConfig);
        const auto mineAlone = csi::buildTractorOnlyPrior(v, standaloneConfigPrior);
        require(mineAlone.ok, "standalone tractor prior: " + mineAlone.message);
        closeLoads(mineAlone.loads, libraryAlone.loads, "tractor prior loads");
        closeStiffness(mineAlone.stiffness, libraryAlone.stiffness, "tractor prior");
        closeCoordinates(mineAlone.coordinates, libraryAlone.coordinates, "tractor prior");
        for (std::size_t i = 0; i < 3; ++i) {
            for (std::size_t j = 0; j < 3; ++j) {
                close(mine.coordinateCovariance[i][j], library.coordinateCovariance[i][j],
                      "prior covariance (B5)");
                close(mineAlone.coordinateCovariance[i][j], libraryAlone.coordinateCovariance[i][j],
                      "tractor prior covariance (B5)");
            }
        }
        const auto slip = csi::priorSlipPerLateralAcceleration(
            csi::CorneringStiffnessIdentifier::axleLoads(v), standaloneConfigPrior);
        const auto librarySlip = truck_model::priorSlipPerLateralAcceleration(loads, libraryConfig);
        const auto slipAlone = csi::priorSlipPerLateralAcceleration(
            csi::CorneringStiffnessIdentifier::tractorOnlyAxleLoads(v), standaloneConfigPrior);
        const auto librarySlipAlone =
            truck_model::priorSlipPerLateralAcceleration(tractorLoads, libraryConfig);
        for (std::size_t i = 0; i < 3; ++i) {
            close(slip[i], librarySlip[i], "prior slip (S40)");
            close(slipAlone[i], librarySlipAlone[i], "tractor prior slip (S40)");
        }
    }

    const truck_model::CorneringStiffness truth{224.9e3, 585.5e3, 724.1e3};
    const csi::Stiffness stiffness{truth.tractorFront, truth.tractorRear, truth.semitrailer};
    const auto coordinates = truck_model::coordinatesFromStiffness(loads, truth);
    const auto mineCoordinates =
        csi::coordinatesFromStiffness(csi::CorneringStiffnessIdentifier::axleLoads(v), stiffness);
    closeCoordinates(mineCoordinates, coordinates, "coordinates (S12)");
    closeStiffness(
        csi::stiffnessFromCoordinates(csi::CorneringStiffnessIdentifier::axleLoads(v),
                                      mineCoordinates),
        truck_model::stiffnessFromCoordinates(loads, coordinates), "stiffness from coordinates");
    const auto jacobian = truck_model::stiffnessJacobian(loads, coordinates);
    const auto mineJacobian =
        csi::stiffnessJacobian(csi::CorneringStiffnessIdentifier::axleLoads(v), mineCoordinates);
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            close(mineJacobian[i][j], jacobian[i][j], "stiffness Jacobian (S17)");
        }
    }
    for (const auto& c : std::vector<csi::Vec3>{mineCoordinates,
                                                {0.004, 0.006, 0.005},
                                                {-0.006, -0.002, 0.005},
                                                {0.001, 0.0, -1.0e-3}}) {
        require(csi::coordinatesAdmissible(c) ==
                    truck_model::coordinatesAdmissible({c[0], c[1], c[2]}),
                "standalone admissibility equals the library's");
    }
    const double g = truck_model::kStiffnessGravity;
    const double front = tractorLoads.tractorFront / (g * truth.tractorFront);
    const double rear = tractorLoads.tractorRear / (g * truth.tractorRear);
    const auto aloneCoordinates = csi::coordinatesFromStiffness(
        csi::CorneringStiffnessIdentifier::tractorOnlyAxleLoads(v), stiffness,
        csi::VehicleConfiguration::tractorOnly);
    closeCoordinates(aloneCoordinates, {front - rear, 0.0, rear}, "tractor coordinates");
    const auto aloneStiffness = csi::stiffnessFromCoordinates(
        csi::CorneringStiffnessIdentifier::tractorOnlyAxleLoads(v), aloneCoordinates,
        csi::VehicleConfiguration::tractorOnly);
    close(aloneStiffness.tractorFront, truth.tractorFront, "tractor coordinates round trip C1f");
    close(aloneStiffness.tractorRear, truth.tractorRear, "tractor coordinates round trip C1r");
    require(aloneStiffness.semitrailer == 0.0, "no C2r alone");

    const auto vehicle = truck_model::withStiffness(geometry, truth);
    const auto wheelbases = truck_model::equivalentWheelbases(vehicle);
    const auto mineWheelbases = csi::equivalentWheelbases(v, stiffness);
    close(mineWheelbases.tractor, wheelbases.tractor, "L1eq (S14)");
    close(mineWheelbases.articulation, wheelbases.articulation, "Lar,eq (S14)");
    close(csi::tractorOnlyEquivalentWheelbase(v, stiffness),
          truck_model::tractorOnlyEquivalentWheelbase(vehicle), "tractor L1eq (S37c)");

    for (const double speed : {5.0, 12.0, 20.0, 27.0}) {
        auto p = vehicle;
        p.vx = speed;
        const auto tractor = truck_model::buildTractorModel(p);
        const auto mineTractor = csi::CorneringStiffnessIdentifier::tractorModel(v, stiffness, speed);
        const auto k27 = truck_model::buildDynamicModel(p);
        const auto mineK27 = csi::CorneringStiffnessIdentifier::model(v, stiffness, speed);
        for (std::size_t i = 0; i < 4; ++i) {
            for (std::size_t j = 0; j < 4; ++j) {
                expectRelative(mineK27.a[i][j], k27.a[i][j], 1.0e-12, "standalone (K27) A");
                if (i < 2 && j < 2) {
                    close(mineTractor.a[i][j], tractor.a[i][j], "(S37b) A");
                }
            }
            expectRelative(mineK27.b[i], k27.b[i], 1.0e-12, "standalone (K27) B");
            if (i < 2) {
                close(mineTractor.b[i], tractor.b[i], "(S37b) B");
            }
        }
    }

    const truck_model::PeriodicDirectConfig library;
    const csi::PeriodicPsoConfig mine;
    const auto direct = standaloneConfig(library.direct);
    const auto& d = mine.direct;
    require(d.leadIn == direct.leadIn && d.yawRateNoiseStd == direct.yawRateNoiseStd &&
                d.accelerationNoiseStd == direct.accelerationNoiseStd &&
                d.lidarNoiseStd == direct.lidarNoiseStd &&
                d.lidarDelayJitterStd == direct.lidarDelayJitterStd &&
                d.useAccelerometer == direct.useAccelerometer &&
                d.imuLeverArm == direct.imuLeverArm && d.lidarDelay == direct.lidarDelay &&
                d.maximumLidarDelay == direct.maximumLidarDelay &&
                d.estimateLidarDelay == direct.estimateLidarDelay &&
                d.estimateYawRateBias == direct.estimateYawRateBias &&
                d.yawRateBias == direct.yawRateBias &&
                d.minimumCoefficient == direct.minimumCoefficient &&
                d.maximumCoefficient == direct.maximumCoefficient &&
                d.minimumSpeed == direct.minimumSpeed && d.particles == direct.particles &&
                d.swarmIterations == direct.swarmIterations &&
                d.stallIterations == direct.stallIterations &&
                d.stallTolerance == direct.stallTolerance && d.inertia == direct.inertia &&
                d.cognitive == direct.cognitive && d.social == direct.social &&
                d.velocityLimit == direct.velocityLimit && d.seed == direct.seed &&
                d.refinementIterations == direct.refinementIterations,
            "standalone direct defaults equal the library's");
    require(mine.straightSteeringStd == library.straightSteeringStd &&
                mine.straightYawRateStd == library.straightYawRateStd &&
                mine.straightAccelerationStd == library.straightAccelerationStd &&
                mine.straightYawRateLevel == library.straightYawRateLevel &&
                mine.yawRateReference == library.yawRateReference &&
                mine.minimumSpeed == library.minimumSpeed &&
                mine.segmentLength == library.segmentLength &&
                mine.minimumSegmentLength == library.minimumSegmentLength &&
                mine.batchPeriod == library.batchPeriod &&
                mine.minimumSegments == library.minimumSegments &&
                mine.maximumSegments == library.maximumSegments &&
                mine.loadChangeThreshold == library.loadChangeThreshold &&
                mine.payloadResetThreshold == library.payloadResetThreshold &&
                mine.minimumSemitrailerMass == library.minimumSemitrailerMass &&
                mine.maximumSemitrailerMass == library.maximumSemitrailerMass &&
                mine.maximumAccelerometerResidual == library.maximumAccelerometerResidual &&
                mine.maximumRelativeStd == library.maximumRelativeStd &&
                sameAxle(mine.prior.tractorRear, library.prior.tractorRear),
            "standalone periodic defaults equal the library's");
}

// Section 9.10 / appendix D: alone the standalone class gives the library's
// tractor criterion and estimate (calibrateTractorStiffnessDirect).
void testStandaloneTractorModeMatchesLibrary() {
    auto geometry = stiffness_study::studyGeometry(18000.0);
    const stiffness_study::TruthVehicle truth(stiffness_study::defaultTruthTractor(geometry));
    const std::vector<stiffness_study::ManoeuvreProfile> manoeuvres{
        stiffness_study::quasiSteadyStaircase(truth, 15.0, {0.5, 1.0, 1.5}, 4.0, 3.0),
        stiffness_study::pseudoRandomSteer(truth, 18.0, 1.0, 0.05, 1.5, 40.0, 5),
        stiffness_study::sineSteer(truth, 12.0, 1.5, 0.3, 4)};
    stiffness_study::SensorConfig sensors;
    sensors.seed = 2400;
    const auto segments = simulateSegments(truth, manoeuvres, sensors);
    geometry.tractorRearGroupRadius = 0.3;  // exercises the group term of (S37b)
    const auto config = directConfigFor(sensors);
    const auto library = truck_model::calibrateTractorStiffnessDirect(geometry, segments, config);

    const csi::CorneringStiffnessIdentifier identifier(
        standaloneVehicle(geometry), csi::VehicleConfiguration::tractorOnly, standaloneConfig(config));
    const auto data = standaloneSegments(segments);
    const double libraryCost = truck_model::TractorOutputErrorProblem(geometry, segments, config)
                                   .evaluate(library.stiffness)
                                   .cost;
    expectRelative(identifier.criterion(data, {library.stiffness.tractorFront,
                                               library.stiffness.tractorRear, 0.0},
                                        0.0),
                   libraryCost, 1.0e-12, "standalone tractor criterion equals the library's");
    const auto r = identifier.identify(data);
    require(r.ok, "standalone tractor identification succeeds: " + r.message);
    expectRelative(r.stiffness.tractorFront, library.stiffness.tractorFront, 1.0e-9,
                   "standalone tractor C1f");
    expectRelative(r.stiffness.tractorRear, library.stiffness.tractorRear, 1.0e-9,
                   "standalone tractor C1r");
    expectRelative(r.cost, library.cost, 1.0e-9, "standalone tractor J");
    require(r.evaluations == library.evaluations && r.iterations == library.iterations &&
                r.refinementSteps == library.refinementSteps,
            "standalone tractor swarm takes the library's path");
    require(r.stiffness.semitrailer == 0.0 && r.lidarDelay == 0.0 && r.lidarDelayStd == 0.0 &&
                library.stiffness.semitrailer == 0.0 && r.normalizedResidual[1] == 0.0,
            "standalone tractor: no C2r, no delay, no lidar");
    expectRelative(r.accelerometerScale, library.accelerometerScale, 1.0e-9,
                   "standalone tractor accelerometer scale");
    expectAbsolute(r.yawRateBias, library.offsets.yawRate, 1.0e-15, "standalone tractor gyro bias");
    for (std::size_t i = 0; i < 2; ++i) {
        expectRelative(r.relativeStd[i], library.relativeStd[i], 1.0e-6,
                       "standalone tractor 1 sigma");
    }
    expectRelative(r.coordinates[0], library.coordinates.understeerGradient, 1.0e-9,
                   "standalone tractor K_us");
    expectRelative(r.coordinates[2], library.coordinates.slipLevel, 1.0e-9, "standalone tractor l");
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            const double expected = library.coordinateCovariance[i][j];
            const double actual = r.coordinateCovariance[i][j];
            require(std::isnan(expected) == std::isnan(actual),
                    "standalone tractor covariance has the library's NaN entries");
            if (!std::isnan(expected)) {
                expectRelative(actual, expected, 1.0e-6, "standalone tractor covariance");
            }
        }
    }
    require(r.coordinates[1] == 0.0 && std::isnan(r.relativeStd[2]) &&
                std::isnan(library.relativeStd[2]),
            "standalone tractor: K_ar zero, sigma of C2r NaN");
}

// Section 9.10 / appendix E: fed the same samples, lidar packets, total-mass
// estimates and coupling changes, csi::PeriodicPsoIdentifier publishes what
// PeriodicDirectIdentifier publishes: alone, coupled with a loading event,
// alone, coupled again; short segments and a small swarm keep it quick. Run
// with the default result gates, which reject every batch of these hard
// test-track manoeuvres (accelerometer residual 1.20-1.40 against the
// nonlinear truth; 1 sigma of C2r above 3 % with two segments), and with
// looser gates that let most of them through.
void testStandalonePeriodicMatchesLibrary() {
    const auto geometry = stiffness_study::studyGeometry(18000.0);
    const stiffness_study::TruthVehicle alone(stiffness_study::defaultTruthTractor(geometry));
    const stiffness_study::TruthVehicle coupled(stiffness_study::defaultTruthVehicle(geometry));
    auto sensors = productionSensors(700);
    struct Leg {
        truck_model::VehicleConfiguration configuration{};
        std::vector<stiffness_study::SimulatedRun> runs;
        // > 0: one estimate per second from 30 s into the leg, 30 % more
        // (a loading event) from 100 s on.
        double totalMass{};
    };
    const auto runs = [&](const stiffness_study::TruthVehicle& truth, double speed) {
        std::vector<stiffness_study::SimulatedRun> out;
        for (const auto& manoeuvre :
             {stiffness_study::quasiSteadyStaircase(truth, speed, {0.5, 1.0, 1.5}, 3.0, 2.0),
              stiffness_study::pseudoRandomSteer(truth, speed + 3.0, 1.0, 0.05, 1.5, 30.0, 9),
              stiffness_study::sineSteer(truth, speed - 3.0, 1.5, 0.3, 4),
              stiffness_study::quasiSteadyStaircase(truth, speed + 3.0, {0.5, 1.0, 1.5}, 3.0, 2.0),
              stiffness_study::pseudoRandomSteer(truth, speed, 1.0, 0.05, 1.5, 30.0, 11)}) {
            out.push_back(stiffness_study::simulateRun(truth, manoeuvre, sensors));
            ++sensors.seed;
        }
        return out;
    };
    const std::vector<Leg> legs{
        {truck_model::VehicleConfiguration::tractorOnly, runs(alone, 15.0), 0.0},
        {truck_model::VehicleConfiguration::semitrailer, runs(coupled, 15.0),
         geometry.m1 + geometry.m2},
        {truck_model::VehicleConfiguration::tractorOnly, runs(alone, 18.0), 0.0}};

    truck_model::PeriodicDirectConfig defaults;
    defaults.yawRateReference = stiffness_study::standstillGyroBias(sensors);
    defaults.segmentLength = 30.0;
    defaults.minimumSegmentLength = 8.0;
    defaults.batchPeriod = 50.0;
    defaults.minimumSegments = 2;
    defaults.maximumSegments = 5;
    defaults.direct = directConfigFor(sensors);
    defaults.direct.swarm.particles = 8;
    defaults.direct.swarm.iterations = 15;
    defaults.direct.swarm.stallIterations = 5;
    defaults.direct.refinementIterations = 3;

    struct Coverage {
        std::vector<std::size_t> published;  // batches per leg
        std::vector<std::size_t> gated;
        std::size_t publications{};
        std::size_t batchPublications{};
        std::uint64_t generation{};
    };
    const auto compare = [&](const truck_model::PeriodicDirectConfig& config,
                             const std::string& what) {
        csi::PeriodicPsoConfig mine;
        mine.direct = standaloneConfig(config.direct);
        mine.yawRateReference = config.yawRateReference;
        mine.segmentLength = config.segmentLength;
        mine.minimumSegmentLength = config.minimumSegmentLength;
        mine.batchPeriod = config.batchPeriod;
        mine.minimumSegments = config.minimumSegments;
        mine.maximumSegments = config.maximumSegments;
        mine.maximumAccelerometerResidual = config.maximumAccelerometerResidual;
        mine.maximumRelativeStd = config.maximumRelativeStd;
        truck_model::PeriodicDirectIdentifier library(geometry, legs.front().configuration, config);
        csi::PeriodicPsoIdentifier standalone(standaloneVehicle(geometry),
                                              standaloneConfiguration(legs.front().configuration),
                                              mine);
        require(standalone.validationError().empty(),
                what + " configuration: " + standalone.validationError());
        Coverage coverage;
        const auto poll = [&](double now) {
            const auto a = library.poll(now);
            const auto b = standalone.poll(now);
            require(a.has_value() == b.has_value(), what + " publishes when the library does");
            if (a) {
                ++coverage.publications;
                coverage.batchPublications += a->fromBatch ? 1 : 0;
                require(b->time == a->time &&
                            b->configuration == standaloneConfiguration(a->configuration) &&
                            b->fromBatch == a->fromBatch,
                        what + ": publication time, configuration and origin");
                expectRelative(b->stiffness.tractorFront, a->stiffness.tractorFront, 1.0e-9,
                               what + " C1f");
                expectRelative(b->stiffness.tractorRear, a->stiffness.tractorRear, 1.0e-9,
                               what + " C1r");
                expectRelative(b->stiffness.semitrailer, a->stiffness.semitrailer, 1.0e-9,
                               what + " C2r");
            }
        };
        double clock = 0.0;
        for (const auto& leg : legs) {
            library.setConfiguration(leg.configuration);
            standalone.setConfiguration(standaloneConfiguration(leg.configuration));
            poll(clock);
            const double legStart = clock;
            const auto publishedBefore = library.status().batches;
            const auto gatedBefore = library.status().gatedBatches;
            double nextMass = 30.0;
            for (const auto& run : leg.runs) {
                std::size_t next = 0;
                for (const auto& raw : run.segment.samples) {
                    auto sample = raw;
                    sample.time += clock;
                    library.addSample(sample);
                    standalone.addSample(standaloneSample(sample));
                    while (next < run.segment.lidar.size() &&
                           run.segment.lidar[next].arrivalTime <= raw.time) {
                        auto packet = run.segment.lidar[next++];
                        packet.arrivalTime += clock;
                        library.addLidar(packet);
                        standalone.addLidar({packet.arrivalTime, packet.articulation});
                    }
                    const double elapsed = sample.time - legStart;
                    if (leg.totalMass > 0.0 && elapsed >= nextMass) {
                        const double mass =
                            elapsed < 100.0
                                ? stiffness_study::totalMassEstimate(leg.totalMass, elapsed)
                                : 1.3 * leg.totalMass;
                        library.setTotalMass(mass);
                        standalone.setTotalMass(mass);
                        nextMass += 1.0;
                    }
                    poll(sample.time);
                }
                clock += run.segment.samples.back().time + sensors.samplePeriod;
            }
            const auto& a = library.status();
            const auto& b = standalone.status();
            coverage.published.push_back(a.batches - publishedBefore);
            coverage.gated.push_back(a.gatedBatches - gatedBefore);
            require(a.batches == b.batches && a.failedBatches == b.failedBatches &&
                        a.gatedBatches == b.gatedBatches &&
                        a.storedSegments == b.storedSegments &&
                        a.collectedSegments == b.collectedSegments &&
                        a.collectedSeconds == b.collectedSeconds &&
                        a.pendingSeconds == b.pendingSeconds &&
                        a.semitrailerMass == b.semitrailerMass && a.fromBatch == b.fromBatch,
                    what + ": status equals the library's");
            // The last result, published or gated, is kept for diagnostics.
            expectRelative(b.lastResult.stiffness.tractorRear, a.lastResult.stiffness.tractorRear,
                           1.0e-9, what + ": last result C1r");
            expectRelative(b.lastResult.normalizedResidual[2], a.lastResult.normalizedResidual[2],
                           1.0e-9, what + ": last result accelerometer residual");
            expectRelative(b.lastResult.relativeStd[1], a.lastResult.relativeStd[1], 1.0e-6,
                           what + ": last result 1 sigma of C1r");
            clock += 60.0;
        }
        // Coupled again: the memory of the last published coupled batch
        // carried to the nominal loads (S40a), or the prior.
        library.setConfiguration(truck_model::VehicleConfiguration::semitrailer);
        standalone.setConfiguration(csi::VehicleConfiguration::semitrailer);
        poll(clock);
        require(library.status().failedBatches == 0, what + ": no batch fails");
        coverage.generation = standalone.status().generation;
        return coverage;
    };

    const auto strict = compare(defaults, "standalone periodic, default gates");
    auto looser = defaults;
    looser.maximumAccelerometerResidual = 1.27;
    looser.maximumRelativeStd = 0.034;
    const auto open = compare(looser, "standalone periodic, looser gates");
    const auto sum = [](const std::vector<std::size_t>& values) {
        return std::accumulate(values.begin(), values.end(), std::size_t{0});
    };
    bool covered = strict.generation == 4 && open.generation == 4 && sum(strict.published) == 0 &&
                   open.publications > open.batchPublications + 4 && sum(open.gated) >= 1;
    for (std::size_t leg = 0; leg < legs.size(); ++leg) {
        covered = covered && strict.gated[leg] >= 1 && open.published[leg] >= 1;
    }
    if (!covered) {
        std::cerr << "periodic comparison, published / gated batches per leg: default gates";
        for (std::size_t leg = 0; leg < strict.gated.size(); ++leg) {
            std::cerr << ' ' << strict.published[leg] << '/' << strict.gated[leg];
        }
        std::cerr << ", looser gates";
        for (std::size_t leg = 0; leg < open.gated.size(); ++leg) {
            std::cerr << ' ' << open.published[leg] << '/' << open.gated[leg];
        }
        std::cerr << '\n';
    }
    require(covered,
            "the comparison covers gated and published batches in every leg, start values, "
            "mass updates and a payload reset");
}

csi::GradientRegressionConfig standaloneGradient(const truck_model::GradientRegressionConfig& g) {
    csi::GradientRegressionConfig out;
    out.steadinessWindow = g.steadinessWindow;
    out.maximumYawRateSpread = g.maximumYawRateSpread;
    out.maximumAccelerationSpread = g.maximumAccelerationSpread;
    out.maximumSpeedSpread = g.maximumSpeedSpread;
    out.minimumSpeed = g.minimumSpeed;
    out.maximumLateralAcceleration = g.maximumLateralAcceleration;
    out.articulationSettling = g.articulationSettling;
    out.lidarDelayJitter = g.lidarDelayJitter;
    out.decimation = g.decimation;
    out.forgettingTime = g.forgettingTime;
    out.accelerometerScale = g.accelerometerScale;
    out.accelerometerBias = g.accelerometerBias;
    out.yawRateBias = g.yawRateBias;
    out.minimumWeight = g.minimumWeight;
    out.minimumSideWeight = g.minimumSideWeight;
    out.sideThreshold = g.sideThreshold;
    return out;
}

csi::PredictionErrorConfig standalonePrediction(const truck_model::PredictionErrorConfig& p) {
    csi::PredictionErrorConfig out;
    out.yawRateNoiseStd = p.yawRateNoiseStd;
    out.accelerationNoiseStd = p.accelerationNoiseStd;
    out.lidarNoiseStd = p.lidarNoiseStd;
    out.lidarDelayJitterStd = p.lidarDelayJitterStd;
    out.useAccelerometer = p.useAccelerometer;
    out.accelerometerScale = p.accelerometerScale;
    out.imuLeverArm = p.imuLeverArm;
    out.disturbanceDensity = p.disturbanceDensity;
    out.lateralVelocityDensity = p.lateralVelocityDensity;
    out.yawRateDensity = p.yawRateDensity;
    out.semitrailerYawRateDensity = p.semitrailerYawRateDensity;
    out.initialLateralVelocityStd = p.initialLateralVelocityStd;
    out.initialYawRateStd = p.initialYawRateStd;
    out.initialArticulationStd = p.initialArticulationStd;
    out.initialDisturbanceStd = p.initialDisturbanceStd;
    for (std::size_t i = 0; i < 4; ++i) {
        out.initialOffsets[i] = p.initialOffsets[i];
    }
    out.steeringOffsetStd = p.steeringOffsetStd;
    out.yawRateBiasStd = p.yawRateBiasStd;
    out.accelerationBiasStd = p.accelerationBiasStd;
    out.lidarOffsetStd = p.lidarOffsetStd;
    out.minimumSpeed = p.minimumSpeed;
    out.delayLower = p.delayLower;
    out.delayUpper = p.delayUpper;
    return out;
}

csi::ScoringOptions standaloneScoring(const truck_model::ScoringOptions& s) {
    csi::ScoringOptions out;
    out.maximumIterations = s.maximumIterations;
    out.initialDamping = s.initialDamping;
    out.costTolerance = s.costTolerance;
    out.stepTolerance = s.stepTolerance;
    out.scale = s.scale;
    out.lower = s.lower;
    out.upper = s.upper;
    out.finiteDifferenceStep = s.finiteDifferenceStep;
    return out;
}

csi::TyreAxleSpec standaloneAxle(const truck_model::TyreAxleSpec& a) {
    return {a.tyres, a.nominalTyreLoad, a.corneringCoefficient, a.loadSensitivity};
}

// Every field the online identifier reads. Not mapped: gradient.lidarDelay
// (the identifier replaces it by lidarDelay) and
// prediction.shareOffsetsAcrossSegments (a window is a single segment).
csi::OnlineIdentifierConfig standaloneOnlineConfig(const truck_model::OnlineIdentifierConfig& c) {
    csi::OnlineIdentifierConfig out;
    out.gradient = standaloneGradient(c.gradient);
    out.understeerGradientStdFloor = c.understeerGradientStdFloor;
    out.articulationGradientStdFloor = c.articulationGradientStdFloor;
    out.regressionStdFloor = c.regressionStdFloor;
    out.publishPeriod = c.publishPeriod;
    out.minimumRelativeChange = c.minimumRelativeChange;
    out.maximumRelativeStep = c.maximumRelativeStep;
    out.maximumRelativeDeviation = c.maximumRelativeDeviation;
    out.windowEnabled = c.windowEnabled;
    out.windowLength = c.windowLength;
    out.windowPeriod = c.windowPeriod;
    out.windowMinimumAccelerationStd = c.windowMinimumAccelerationStd;
    out.windowInformationGain = c.windowInformationGain;
    out.prediction = standalonePrediction(c.prediction);
    out.scoring = standaloneScoring(c.scoring);
    out.lidarDelay = c.lidarDelay;
    out.prior.tractorFront = standaloneAxle(c.prior.tractorFront);
    out.prior.tractorRear = standaloneAxle(c.prior.tractorRear);
    out.prior.semitrailer = standaloneAxle(c.prior.semitrailer);
    out.prior.steering = {c.prior.steering.totalTrail, c.prior.steering.steeringStiffness};
    out.prior.relativeStd = c.prior.relativeStd;
    out.loadChangeThreshold = c.loadChangeThreshold;
    out.loadChangeRelativeStd = c.loadChangeRelativeStd;
    out.configurationChangeRelativeStd = c.configurationChangeRelativeStd;
    out.rememberSemitrailer = c.rememberSemitrailer;
    out.minimumSemitrailerMass = c.minimumSemitrailerMass;
    out.maximumSemitrailerMass = c.maximumSemitrailerMass;
    return out;
}

bool sameGradient(const csi::GradientRegressionConfig& a, const csi::GradientRegressionConfig& b) {
    return a.steadinessWindow == b.steadinessWindow && a.maximumYawRateSpread == b.maximumYawRateSpread &&
           a.maximumAccelerationSpread == b.maximumAccelerationSpread &&
           a.maximumSpeedSpread == b.maximumSpeedSpread && a.minimumSpeed == b.minimumSpeed &&
           a.maximumLateralAcceleration == b.maximumLateralAcceleration &&
           a.articulationSettling == b.articulationSettling &&
           a.lidarDelayJitter == b.lidarDelayJitter && a.decimation == b.decimation &&
           a.forgettingTime == b.forgettingTime && a.accelerometerScale == b.accelerometerScale &&
           a.accelerometerBias == b.accelerometerBias && a.yawRateBias == b.yawRateBias &&
           a.minimumWeight == b.minimumWeight && a.minimumSideWeight == b.minimumSideWeight &&
           a.sideThreshold == b.sideThreshold;
}

bool samePrediction(const csi::PredictionErrorConfig& a, const csi::PredictionErrorConfig& b) {
    return a.yawRateNoiseStd == b.yawRateNoiseStd && a.accelerationNoiseStd == b.accelerationNoiseStd &&
           a.lidarNoiseStd == b.lidarNoiseStd && a.lidarDelayJitterStd == b.lidarDelayJitterStd &&
           a.useAccelerometer == b.useAccelerometer && a.accelerometerScale == b.accelerometerScale &&
           a.imuLeverArm == b.imuLeverArm && a.disturbanceDensity == b.disturbanceDensity &&
           a.lateralVelocityDensity == b.lateralVelocityDensity &&
           a.yawRateDensity == b.yawRateDensity &&
           a.semitrailerYawRateDensity == b.semitrailerYawRateDensity &&
           a.initialLateralVelocityStd == b.initialLateralVelocityStd &&
           a.initialYawRateStd == b.initialYawRateStd &&
           a.initialArticulationStd == b.initialArticulationStd &&
           a.initialDisturbanceStd == b.initialDisturbanceStd && a.initialOffsets == b.initialOffsets &&
           a.steeringOffsetStd == b.steeringOffsetStd && a.yawRateBiasStd == b.yawRateBiasStd &&
           a.accelerationBiasStd == b.accelerationBiasStd && a.lidarOffsetStd == b.lidarOffsetStd &&
           a.minimumSpeed == b.minimumSpeed && a.delayLower == b.delayLower &&
           a.delayUpper == b.delayUpper;
}

bool sameScoring(const csi::ScoringOptions& a, const csi::ScoringOptions& b) {
    return a.maximumIterations == b.maximumIterations && a.initialDamping == b.initialDamping &&
           a.costTolerance == b.costTolerance && a.stepTolerance == b.stepTolerance &&
           a.scale == b.scale && a.lower == b.lower && a.upper == b.upper &&
           a.finiteDifferenceStep == b.finiteDifferenceStep;
}

bool sameOnlineConfig(const csi::OnlineIdentifierConfig& a, const csi::OnlineIdentifierConfig& b) {
    const auto sameAxle = [](const csi::TyreAxleSpec& x, const csi::TyreAxleSpec& y) {
        return x.tyres == y.tyres && x.nominalTyreLoad == y.nominalTyreLoad &&
               x.corneringCoefficient == y.corneringCoefficient && x.loadSensitivity == y.loadSensitivity;
    };
    return sameGradient(a.gradient, b.gradient) &&
           a.understeerGradientStdFloor == b.understeerGradientStdFloor &&
           a.articulationGradientStdFloor == b.articulationGradientStdFloor &&
           a.regressionStdFloor == b.regressionStdFloor && a.publishPeriod == b.publishPeriod &&
           a.minimumRelativeChange == b.minimumRelativeChange &&
           a.maximumRelativeStep == b.maximumRelativeStep &&
           a.maximumRelativeDeviation == b.maximumRelativeDeviation &&
           a.windowEnabled == b.windowEnabled && a.windowLength == b.windowLength &&
           a.windowPeriod == b.windowPeriod &&
           a.windowMinimumAccelerationStd == b.windowMinimumAccelerationStd &&
           a.windowInformationGain == b.windowInformationGain &&
           samePrediction(a.prediction, b.prediction) && sameScoring(a.scoring, b.scoring) &&
           a.lidarDelay == b.lidarDelay && sameAxle(a.prior.tractorFront, b.prior.tractorFront) &&
           sameAxle(a.prior.tractorRear, b.prior.tractorRear) &&
           sameAxle(a.prior.semitrailer, b.prior.semitrailer) &&
           a.prior.steering.totalTrail == b.prior.steering.totalTrail &&
           a.prior.steering.steeringStiffness == b.prior.steering.steeringStiffness &&
           a.prior.relativeStd == b.prior.relativeStd && a.loadChangeThreshold == b.loadChangeThreshold &&
           a.loadChangeRelativeStd == b.loadChangeRelativeStd &&
           a.configurationChangeRelativeStd == b.configurationChangeRelativeStd &&
           a.rememberSemitrailer == b.rememberSemitrailer &&
           a.minimumSemitrailerMass == b.minimumSemitrailerMass &&
           a.maximumSemitrailerMass == b.maximumSemitrailerMass;
}

void requireSameOnlineUpdate(const std::optional<truck_model::OnlineIdentifierUpdate>& a,
                             const std::optional<csi::OnlineIdentifierUpdate>& b,
                             const std::string& what) {
    require(a.has_value() == b.has_value(), what + " publishes when the library does");
    if (a) {
        require(b->time == a->time && b->configuration == standaloneConfiguration(a->configuration) &&
                    b->steadyStateUsed == a->steadyStateUsed && b->windowUsed == a->windowUsed &&
                    b->restarted == a->restarted,
                what + ": publication time, configuration and flags");
        expectRelative(b->stiffness.tractorFront, a->stiffness.tractorFront, 1.0e-9, what + " C1f");
        expectRelative(b->stiffness.tractorRear, a->stiffness.tractorRear, 1.0e-9, what + " C1r");
        expectRelative(b->stiffness.semitrailer, a->stiffness.semitrailer, 1.0e-9, what + " C2r");
        expectRelative(b->coordinates[0], a->coordinates.understeerGradient, 1.0e-9, what + " K_us");
        expectRelative(b->coordinates[1], a->coordinates.articulationGradient, 1.0e-9, what + " K_ar");
        expectRelative(b->coordinates[2], a->coordinates.slipLevel, 1.0e-9, what + " l");
    }
}

void requireSameOnlineStatus(const truck_model::OnlineIdentifierStatus& a,
                             const csi::OnlineIdentifierStatus& b, const std::string& what) {
    require(b.configuration == standaloneConfiguration(a.configuration) &&
                b.publications == a.publications && b.windowSolves == a.windowSolves &&
                b.windowAccepted == a.windowAccepted &&
                b.configurationChanges == a.configurationChanges &&
                b.payloadChanges == a.payloadChanges && b.lastEvaluationTime == a.lastEvaluationTime,
            what + ": status counters");
    expectRelative(b.semitrailerMass, a.semitrailerMass, 1.0e-9, what + " m2");
    expectRelative(b.slipLevelVariance, a.slipLevelVariance, 1.0e-9, what + " Var l");
    expectRelative(b.stiffness.tractorFront, a.stiffness.tractorFront, 1.0e-9, what + " C1f");
    expectRelative(b.stiffness.tractorRear, a.stiffness.tractorRear, 1.0e-9, what + " C1r");
    expectRelative(b.stiffness.semitrailer, a.stiffness.semitrailer, 1.0e-9, what + " C2r");
    expectRelative(b.coordinates[0], a.coordinates.understeerGradient, 1.0e-9, what + " K_us");
    expectRelative(b.coordinates[1], a.coordinates.articulationGradient, 1.0e-9, what + " K_ar");
    expectRelative(b.coordinates[2], a.coordinates.slipLevel, 1.0e-9, what + " l");
    const auto sameFit = [&](const truck_model::LinearFit& x, const csi::LinearFit& y,
                             const std::string& name) {
        require(y.valid == x.valid, what + " " + name + " fit validity");
        expectRelative(y.gradient, x.gradient, 1.0e-9, what + " " + name + " gradient");
        expectRelative(y.offset, x.offset, 1.0e-9, what + " " + name + " offset");
        expectRelative(y.covariance[1][1], x.covariance[1][1], 1.0e-9, what + " " + name + " variance");
        expectRelative(y.weight, x.weight, 1.0e-9, what + " " + name + " weight");
    };
    sameFit(a.gradients.steering, b.gradients.steering, "steering");
    sameFit(a.gradients.articulation, b.gradients.articulation, "articulation");
    sameFit(a.gradients.accelerometer, b.gradients.accelerometer, "accelerometer");
}

void requireSameOnlineMemory(const truck_model::OnlineIdentifierMemory& a,
                             const csi::OnlineIdentifierMemory& b, const std::string& what) {
    const auto sameEntry = [&](const truck_model::StiffnessMemoryEntry& x,
                               const csi::StiffnessMemoryEntry& y, const std::string& name) {
        require(y.valid == x.valid, what + " " + name + " memory validity");
        const std::array<double, 3> loads{x.loads.tractorFront, x.loads.tractorRear,
                                          x.loads.semitrailer};
        for (std::size_t i = 0; i < 3; ++i) {
            expectRelative(y.loads[i], loads[i], 1.0e-9, what + " " + name + " memory W");
            expectRelative(y.slip[i], x.slip[i], 1.0e-9, what + " " + name + " memory D");
            expectRelative(y.variance[i], x.variance[i], 1.0e-9, what + " " + name + " memory Var D");
        }
    };
    sameEntry(a.tractorOnly, b.tractorOnly, "tractor-alone");
    sameEntry(a.semitrailer, b.semitrailer, "coupled");
}

// Chapter 9 / appendix F: fed identical samples, lidar packets, total-mass
// estimates and coupling changes, csi::OnlineStiffnessIdentifier publishes
// what OnlineStiffnessIdentifier publishes, through poll() and through
// takeJob / runJob / handBack / publish: the switching scenario of section 9.9
// (quick), a standstill inside the first windows of the last coupling (whose
// solve the library rejects by throwing), a power cycle through memory() into
// the constructor and into importMemory(), and the scenario again with
// rememberSemitrailer, a calibrated accelerometer and an IMU lever arm. The
// default configurations are the library's.
void testStandaloneOnlineMatchesLibrary() {
    require(sameOnlineConfig(standaloneOnlineConfig(truck_model::OnlineIdentifierConfig{}),
                             csi::OnlineIdentifierConfig{}) &&
                sameGradient(standaloneGradient(truck_model::GradientRegressionConfig{}),
                             csi::GradientRegressionConfig{}) &&
                sameGradient(standaloneGradient(truck_model::defaultOnlineGradient()),
                             csi::defaultOnlineGradient()) &&
                samePrediction(standalonePrediction(truck_model::PredictionErrorConfig{}),
                               csi::PredictionErrorConfig{}) &&
                samePrediction(standalonePrediction(truck_model::defaultOnlinePrediction()),
                               csi::defaultOnlinePrediction()) &&
                sameScoring(standaloneScoring(truck_model::ScoringOptions{}), csi::ScoringOptions{}),
            "standalone online defaults equal the library's");

    const auto phases = stiffness_study::defaultSwitchingPhases(true);
    std::vector<stiffness_study::SimulatedRun> runs(phases.size());
    {
        std::vector<std::thread> pool;
        for (std::size_t p = 0; p < phases.size(); ++p) {
            pool.emplace_back([&runs, &phases, p] {
                const bool coupled = phases[p].semitrailerMass > 0.0;
                const auto geometry =
                    stiffness_study::studyGeometry(coupled ? phases[p].semitrailerMass : 18000.0);
                const stiffness_study::TruthVehicle truth(
                    coupled ? stiffness_study::defaultTruthVehicle(geometry)
                            : stiffness_study::defaultTruthTractor(geometry));
                runs[p] = stiffness_study::simulateRun(
                    truth, stiffness_study::highwayDrive(truth, phases[p].duration, phases[p].seed + 7),
                    productionSensors(phases[p].seed));
            });
        }
        for (auto& thread : pool) {
            thread.join();
        }
    }
    const auto nominal = stiffness_study::studyGeometry(18000.0);
    const auto vehicle = standaloneVehicle(nominal);
    const auto configurationOf = [](const stiffness_study::SwitchingPhase& phase) {
        return phase.semitrailerMass > 0.0 ? truck_model::VehicleConfiguration::semitrailer
                                           : truck_model::VehicleConfiguration::tractorOnly;
    };
    const double standstill = 10.0;  // [s] at the start of the last coupling

    const auto compareScenario = [&](const truck_model::OnlineIdentifierConfig& config,
                                     bool withStandstill, bool powerCycle, const std::string& what) {
        const auto mine = standaloneOnlineConfig(config);
        truck_model::OnlineStiffnessIdentifier library(nominal, configurationOf(phases.front()), config);
        csi::OnlineStiffnessIdentifier standalone(vehicle, standaloneConfiguration(configurationOf(phases.front())),
                                                  mine);
        csi::OnlineStiffnessIdentifier asynchronous(
            vehicle, standaloneConfiguration(configurationOf(phases.front())), mine);
        require(standalone.validationError().empty(),
                "standalone online configuration: " + standalone.validationError());
        std::size_t unsolved = 0;
        std::size_t publications = 0;
        const auto cycle = [&](const truck_model::LateralSample& sample,
                               const std::vector<truck_model::LidarPacket>& packets, double mass) {
            library.addSample(sample);
            standalone.addSample(standaloneSample(sample));
            asynchronous.addSample(standaloneSample(sample));
            for (const auto& packet : packets) {
                library.addLidar(packet);
                standalone.addLidar({packet.arrivalTime, packet.articulation});
                asynchronous.addLidar({packet.arrivalTime, packet.articulation});
            }
            if (mass > 0.0) {
                library.setTotalMass(mass);
                standalone.setTotalMass(mass);
                asynchronous.setTotalMass(mass);
            }
            const auto a = library.poll(sample.time);
            requireSameOnlineUpdate(a, standalone.poll(sample.time), what + " poll()");
            if (const auto job = asynchronous.takeJob(sample.time)) {
                const auto outcome = csi::OnlineStiffnessIdentifier::runJob(*job);
                unsolved += outcome.solved ? 0 : 1;
                asynchronous.handBack(outcome);
            }
            requireSameOnlineUpdate(a, asynchronous.publish(sample.time), what + " asynchronous");
            publications += a ? 1 : 0;
        };
        // Feeds a phase from `start`: lidar packets up to each sample, the
        // total-mass estimate once per second from 30 s on while coupled.
        const auto feedPhase = [&](std::size_t p, double start, double until) {
            const auto& run = runs[p];
            const bool coupled = phases[p].semitrailerMass > 0.0;
            const double trueTotal = nominal.m1 + phases[p].semitrailerMass;
            std::size_t next = 0;
            double nextMass = 30.0;
            for (const auto& raw : run.segment.samples) {
                if (raw.time <= until) {
                    auto sample = raw;
                    sample.time += start;
                    std::vector<truck_model::LidarPacket> packets;
                    while (next < run.segment.lidar.size() &&
                           run.segment.lidar[next].arrivalTime <= raw.time) {
                        auto packet = run.segment.lidar[next++];
                        packet.arrivalTime += start;
                        packets.push_back(packet);
                    }
                    double mass = 0.0;
                    if (coupled && raw.time >= nextMass) {
                        mass = stiffness_study::totalMassEstimate(trueTotal, raw.time);
                        nextMass += 1.0;
                    }
                    cycle(sample, packets, mass);
                }
            }
        };
        double clock = 0.0;
        for (std::size_t p = 0; p < phases.size(); ++p) {
            library.setConfiguration(configurationOf(phases[p]));
            standalone.setConfiguration(standaloneConfiguration(configurationOf(phases[p])));
            asynchronous.setConfiguration(standaloneConfiguration(configurationOf(phases[p])));
            double start = clock;
            if (withStandstill && p + 1 == phases.size()) {
                for (std::size_t k = 0; k < 200; ++k) {
                    truck_model::LateralSample still;
                    still.time = clock + 0.05 * static_cast<double>(k);
                    still.steering = 0.12 * kDeg;
                    still.tractorYawRate = 0.15 * kDeg;
                    still.lateralAcceleration = 0.04;
                    still.speed = 0.0;
                    cycle(still, {}, 0.0);
                }
                start += standstill;
            }
            feedPhase(p, start, std::numeric_limits<double>::infinity());
            const auto phaseName = what + " phase " + std::to_string(p);
            requireSameOnlineStatus(library.status(), standalone.status(), phaseName);
            requireSameOnlineStatus(library.status(), asynchronous.status(), phaseName + " asynchronous");
            requireSameOnlineMemory(library.memory(), standalone.memory(), phaseName);
            clock = start + runs[p].segment.samples.back().time + 60.0;
        }
        const auto& status = library.status();
        if (!(status.windowAccepted >= 4 && status.windowSolves > status.windowAccepted + 4 &&
              status.payloadChanges >= 4 && status.configurationChanges == 3 && publications >= 20 &&
              (!withStandstill || unsolved >= 1) && asynchronous.status().discardedWindows == 0)) {
            std::cerr << what << ": windows " << status.windowAccepted << " / " << status.windowSolves
                      << ", unsolved " << unsolved << ", payload changes " << status.payloadChanges
                      << ", publications " << publications << '\n';
        }
        require(status.windowAccepted >= 4 && status.windowSolves > status.windowAccepted + 4 &&
                    status.payloadChanges >= 4 && status.configurationChanges == 3 &&
                    publications >= 20 && (!withStandstill || unsolved >= 1) &&
                    asynchronous.status().discardedWindows == 0,
                what + " covers accepted, rejected and unsolvable windows, payload changes and "
                       "coupling changes");

        if (powerCycle) {
            // Coupled again after a power-down: the memory into the constructor
            // and into importMemory() of a running identifier.
            const auto libraryMemory = library.memory();
            const auto standaloneMemory = standalone.memory();
            requireSameOnlineMemory(libraryMemory, standaloneMemory, what + " stored memory");
            truck_model::OnlineStiffnessIdentifier restarted(
                nominal, truck_model::VehicleConfiguration::semitrailer, config, libraryMemory);
            csi::OnlineStiffnessIdentifier fromConstructor(vehicle, csi::VehicleConfiguration::semitrailer,
                                                           mine, standaloneMemory);
            csi::OnlineStiffnessIdentifier fromImport(vehicle, csi::VehicleConfiguration::semitrailer, mine);
            truck_model::OnlineStiffnessIdentifier libraryPrior(
                nominal, truck_model::VehicleConfiguration::semitrailer, config);
            csi::OnlineStiffnessIdentifier standalonePrior(vehicle, csi::VehicleConfiguration::semitrailer,
                                                           mine);
            requireSameOnlineUpdate(libraryPrior.poll(0.0), standalonePrior.poll(0.0),
                                    what + " coupled start from the prior");
            fromImport.importMemory(standaloneMemory);
            require(fromConstructor.status().rejectedMemoryEntries == 0 &&
                        fromImport.status().rejectedMemoryEntries == 0,
                    "the stored memory is usable");
            const auto& run = runs[1];
            std::size_t next = 0;
            double nextMass = 30.0;
            for (const auto& sample : run.segment.samples) {
                if (sample.time <= 150.0) {
                    restarted.addSample(sample);
                    fromConstructor.addSample(standaloneSample(sample));
                    fromImport.addSample(standaloneSample(sample));
                    while (next < run.segment.lidar.size() &&
                           run.segment.lidar[next].arrivalTime <= sample.time) {
                        const auto& packet = run.segment.lidar[next++];
                        restarted.addLidar(packet);
                        fromConstructor.addLidar({packet.arrivalTime, packet.articulation});
                        fromImport.addLidar({packet.arrivalTime, packet.articulation});
                    }
                    if (sample.time >= nextMass) {
                        const double mass = stiffness_study::totalMassEstimate(
                            nominal.m1 + phases[1].semitrailerMass, sample.time);
                        restarted.setTotalMass(mass);
                        fromConstructor.setTotalMass(mass);
                        fromImport.setTotalMass(mass);
                        nextMass += 1.0;
                    }
                    const auto a = restarted.poll(sample.time);
                    requireSameOnlineUpdate(a, fromConstructor.poll(sample.time),
                                            what + " after the power cycle");
                    requireSameOnlineUpdate(a, fromImport.poll(sample.time),
                                            what + " after importMemory()");
                }
            }
            requireSameOnlineStatus(restarted.status(), fromConstructor.status(),
                                    what + " after the power cycle");
            requireSameOnlineStatus(restarted.status(), fromImport.status(), what + " after importMemory()");
            requireSameOnlineMemory(restarted.memory(), fromImport.memory(), what + " after importMemory()");
        }
    };

    auto config = onlineConfigFor(productionSensors(9100));
    compareScenario(config, true, true, "standalone online");
    const stiffness_study::SensorConfig sensors;
    const double scale = 1.0 + truck_model::kStiffnessGravity * sensors.rollGradient;
    config.rememberSemitrailer = true;
    config.gradient.accelerometerScale = scale;
    config.gradient.accelerometerBias = sensors.accelerationBias;
    config.prediction.accelerometerScale = scale;
    config.prediction.initialOffsets[2] = sensors.accelerationBias;
    config.prediction.imuLeverArm = 0.4;
    compareScenario(config, false, false, "standalone online, variant");
}

}  // namespace

int main() {
    testAxleLoadsBalance();
    testCoordinateRoundTripAndJacobian();
    testSteadyStateRelationsMatchK27();
    testCriticalSpeedFromUndersteerGradient();
    testSteadyStateNullDirection();
    testPriorMatchesHandComputation();
    testTruthVehicleMatchesK27WhenLinear();
    testTriAxleGroupNeedsGroupTerm();
    testSensorModelTiming();
    testGradientRegressionRecoversGradients();
    testInnovationCostEqualsBatchLeastSquares();
    testPredictionErrorRecoversExactModel();
    testMultiStepRecoversExactModel();
    testDirectCalibrationRecoversExactModel();
    testDirectRefinementFinishesDescent();
    testDirectCalibrationRejectsUnstableCandidates();
    testStandaloneIdentifierMatchesLibrary();
    testParticleSwarmFindsGlobalMinimum();
    testSwarmAbsoluteStallIgnoresCostConstants();
    testFisherScoringFitsExponential();
    testOnlineAdapterConvergesWithinLimits();
    testTractorModelMatchesLinearTruth();
    testTractorPredictionErrorRecoversExactModel();
    testOnlineIdentifierMatchesAdapterWhenCoupled();
    testOnlineIdentifierTractorAlone();
    testOnlineIdentifierRemembersAcrossCoupling();
    testTractorDirectCalibrationRecoversExactModel();
    testPeriodicDirectIdentifierRunsBatches();
    testStandaloneFoundationMatchesLibrary();
    testStandaloneTractorModeMatchesLibrary();
    testStandalonePeriodicMatchesLibrary();
    testStandaloneOnlineMatchesLibrary();
    std::cout << "All stiffness estimation tests passed.\n";
    return EXIT_SUCCESS;
}
