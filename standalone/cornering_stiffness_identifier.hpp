// cornering_stiffness_identifier.hpp
//
// Self-contained identification of the axle cornering stiffnesses C1f, C1r,
// C2r of a tractor-semitrailer, or C1f, C1r of the tractor running alone
// (docs/5, chapter 6 and section 9.10; appendix D).
//
// Each test segment starts with straight running. The steering, gyro and
// lidar offsets are the means over those lead-ins (S22). A particle swarm
// then searches theta = [ln C1f, ln C1r, ln C2r] in a box of physical
// coefficients (S32) against the output error of the linear (K27) model of
// docs/1, simulated open loop from the zero state over every whole segment
// (S24)-(S31), the lidar compared at arrival minus the known mean delay;
// Levenberg-Marquardt finishes the descent (S33a) and Gauss-Newton gives the
// statistical uncertainty (S34)-(S36). The tractor alone searches
// theta = [ln C1f, ln C1r] against (S37b), yaw-rate and accelerometer only.
//
// The header also holds what the online layer of docs/5 chapter 9 builds on:
// the tractor-alone loads (S37a) and model (S37b), the tyre-data prior of
// appendix B.1, the stiffness coordinates (S12) and the equivalent wheelbases
// (S14), (S37c); and in csi::detail the generic numerics (xoshiro256**,
// matrix exponential, Cholesky, particle swarm).
//
// C++17 standard library only, header only. No function returns before its
// end and none throws: invalid input is reported in Result::ok / message, or
// as NaN where noted. The numerics follow the reference implementation step by
// step, so both give the same estimate on the same data.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace csi {

using Mat2 = std::array<std::array<double, 2>, 2>;
using Vec2 = std::array<double, 2>;
using Mat3 = std::array<std::array<double, 3>, 3>;
using Vec3 = std::array<double, 3>;
using Mat4 = std::array<std::array<double, 4>, 4>;
using Vec4 = std::array<double, 4>;

// Turns static axle loads into steady lateral forces. D = W / (g C) depends on
// it, so it must be the same wherever D is exchanged. [m/s^2]
inline constexpr double kStiffnessGravity = 9.81;

// ---- Input ----------------------------------------------------------------

// Parameters of docs/1 section 1.2, SI units. Tractor = body 1, semitrailer =
// body 2. A multi-axle group is described by its stiffness-weighted radius of
// gyration about its load centroid (docs/5 (S13a)), which stays at -b1 / -b2:
// 0 for a single axle, s/2 for a tandem, s*sqrt(2/3) for three axles at
// spacing s.
struct Vehicle {
    double m1{};  // tractor mass [kg]
    double i1{};  // tractor yaw inertia [kg m^2]
    double a1{};  // tractor CG to front axle [m]
    double b1{};  // tractor CG to rear axle (group centroid) [m]
    double d1{};  // tractor CG to the hitch, rearwards [m]
    double m2{};  // semitrailer mass [kg]
    double i2{};  // semitrailer yaw inertia [kg m^2]
    double a2{};  // semitrailer CG to the hitch [m]
    double b2{};  // semitrailer CG to its axle (group centroid) [m]
    double tractorRearGroupRadius{};  // lambda_1r [m]
    double semitrailerGroupRadius{};  // lambda_2r [m]
};

// Coupling state (docs/5 section 9.1). Alone the tractor follows (S37b) with
// the loads (S37a); d1 and the semitrailer fields of Vehicle are not used.
enum class VehicleConfiguration { tractorOnly, semitrailer };

// One logged sample (docs/5 section 1.2). Steering is the road-wheel angle as
// the steering sensor reports it (left positive); yaw rate is the tractor's;
// lateral acceleration is the accelerometer reading along y1. Sample times
// strictly increase; 50 Hz is recommended.
struct Sample {
    double time{};                 // [s]
    double steering{};             // [rad]
    double yawRate{};              // [rad/s]
    double lateralAcceleration{};  // [m/s^2]
    double speed{};                // [m/s], > 0
};

// One lidar articulation packet, stamped with its ARRIVAL time on the same
// clock as the samples.
struct LidarPacket {
    double arrivalTime{};   // [s]
    double articulation{};  // theta1 - theta2 [rad]
};

// A continuous record starting with at least Config::leadIn seconds of
// straight running (zero steering, steady speed).
struct Segment {
    std::vector<Sample> samples;
    std::vector<LidarPacket> lidar;
};

struct Stiffness {
    double tractorFront{};  // C1f [N/rad]
    double tractorRear{};   // C1r [N/rad]
    double semitrailer{};   // C2r [N/rad]
};

// Defaults of docs/5 section 7.4.
struct Config {
    double leadIn{2.0};                                  // straight start of each segment [s]
    double yawRateNoiseStd{0.1 * 0.017453292519943295};  // [rad/s]
    double accelerationNoiseStd{0.05};                   // [m/s^2]
    double lidarNoiseStd{0.5 * 0.017453292519943295};    // [rad]
    double lidarDelayJitterStd{0.0866};  // (tau_hi - tau_lo) / sqrt(12) [s]
    bool useAccelerometer{true};
    double imuLeverArm{0.0};             // IMU ahead of the tractor CG [m]
    double lidarDelay{0.25};             // known mean delay; 0 if packets carry the scan time [s]
    double maximumLidarDelay{0.6};       // upper bound of the true delay [s]
    bool estimateLidarDelay{false};      // optional: search the delay as a 4th element
    bool estimateYawRateBias{true};      // false: yawRateBias below is used
    double yawRateBias{};                // e.g. a standstill calibration [rad/s]
    double minimumCoefficient{2.0};      // search box of C / W [1/rad]
    double maximumCoefficient{12.0};
    double minimumSpeed{3.0};            // (K27) scheduling floor [m/s]
    // Particle swarm (S33): constriction form, ring topology.
    std::size_t particles{32};
    std::size_t swarmIterations{150};
    std::size_t stallIterations{25};     // stop after this many iterations ...
    double stallTolerance{1.0};          // ... that lower the best J by <= this
    double inertia{0.7298};
    double cognitive{1.49618};
    double social{1.49618};
    double velocityLimit{0.2};           // fraction of the box width
    std::uint64_t seed{7};
    std::size_t refinementIterations{10};  // Levenberg-Marquardt (S33a); 0: none

    // Empty when usable. The lidar fields are checked in both configurations.
    [[nodiscard]] std::string validationError() const;
};

// ---- Output ---------------------------------------------------------------

struct SegmentDiagnostics {
    // (S36) of this segment: yaw rate, lidar, accelerometer.
    std::array<double, 3> normalizedResidual{};
    // Lead-in mean of the steering minus delta0, of the yaw rate minus b_r:
    // near zero when the segment really starts in straight running.
    double leadInSteering{};  // [rad]
    double leadInYawRate{};   // [rad/s]
};

// Tractor alone: semitrailer stiffness, lidar delay and offset 0, no lidar
// residual, coordinates (K_us, 0, l); the C2r entry of relativeStd and the
// K_ar row and column of coordinateCovariance are NaN.
struct Result {
    bool ok{};
    std::string message;  // why ok is false
    Stiffness stiffness{};
    // Statistical 1 sigma of ln C1f, ln C1r, ln C2r (relative errors) from the
    // Gauss-Newton information (S34); a lower bound, model error excluded.
    std::array<double, 3> relativeStd{};
    double lidarDelay{};     // mean lidar delay used: the known one, or searched [s]
    double lidarDelayStd{};  // 0 when known [s]
    double steeringOffset{};  // delta0 [rad]
    double yawRateBias{};     // b_r [rad/s]
    double lidarOffset{};     // phi0 [rad]
    double accelerometerScale{1.0};
    double accelerometerBias{};  // [m/s^2]
    // (S36): RMS of e / sqrt(S) per channel; about 1 when model and noise fit.
    std::array<double, 3> normalizedResidual{};
    // Stiffness coordinates (S12): K_us, K_ar, l [rad s^2/m] and their
    // covariance (S35), the input of the online layer of docs/5 chapter 9.
    std::array<double, 3> coordinates{};
    Mat3 coordinateCovariance{};
    std::vector<SegmentDiagnostics> segments;
    double cost{};       // J at the estimate
    double swarmCost{};  // J at the swarm optimum, before the refinement
    std::size_t evaluations{};
    std::size_t iterations{};       // swarm iterations
    std::size_t refinementSteps{};  // accepted Levenberg-Marquardt steps
    std::vector<double> swarmHistory;  // best J after each swarm iteration
};

// (K27) of docs/1 at one speed: xDot = a x + b delta, x = [vy1, r1, r2, phi].
struct LinearModel {
    Mat4 a{};
    Vec4 b{};
};

// (S37b) at one speed: zDot = a z + b delta, z = [vy1, r1].
struct TractorLinearModel {
    Mat2 a{};
    Vec2 b{};
};

// ---- Tyre-data prior and stiffness coordinates (docs/5 ch. 3-4, B.1) ------

// Tyres of one axle or axle group, every side and axle counted. The cornering
// coefficient C_tyre / Fz varies linearly with the tyre load (B1). Generic
// defaults, to be replaced with supplier data.
struct TyreAxleSpec {
    int tyres{2};
    double nominalTyreLoad{36000.0};   // load at which the coefficient is quoted, per tyre [N]
    double corneringCoefficient{5.7};  // [1/rad]; 5.73 is 0.1 per degree
    double loadSensitivity{-0.2};      // d(kappa / kappa_nom) / d(Fz / Fz_nom); < 0 degressive
};

// The aligning moment e F1f twists the steering by e F1f / Ks between the
// steering sensor and the road wheels (B3).
struct SteeringComplianceSpec {
    double totalTrail{0.05};          // pneumatic plus caster trail [m]
    double steeringStiffness{1.0e5};  // referred to the road wheels; <= 0 disables [N m/rad]
};

struct StiffnessPriorConfig {
    TyreAxleSpec tractorFront{2, 36000.0, 5.7, -0.2};
    TyreAxleSpec tractorRear{4, 33000.0, 5.7, -0.2};
    TyreAxleSpec semitrailer{6, 44000.0, 5.7, -0.2};
    SteeringComplianceSpec steering{};
    double relativeStd{0.25};  // independent log-normal spread of each C

    // Empty when usable.
    [[nodiscard]] std::string validationError() const;
};

struct StiffnessPrior {
    bool ok{};
    std::string message;  // why ok is false; the numbers are then zero
    Vec3 loads{};         // W1f, W1r, W2r [N]
    Stiffness stiffness{};
    Vec3 coordinates{};   // K_us, K_ar, l (S12) [rad s^2/m]
    Mat3 coordinateCovariance{};  // (B5) [(rad s^2/m)^2]
};

struct EquivalentWheelbases {
    double tractor{};       // L1,eq [m]
    double articulation{};  // Lar,eq [m]
};

// kappa(Fz) Fz of one tyre (B1); NaN when the load drives kappa <= 0. [N/rad]
[[nodiscard]] double tyreCorneringStiffness(const TyreAxleSpec& spec, double tyreLoad);
// The tyres sharing axleLoad equally; NaN unless axleLoad is finite and > 0
// and every kappa > 0. [N/rad]
[[nodiscard]] double axleCorneringStiffness(const TyreAxleSpec& spec, double axleLoad);
// C / (1 + C e / Ks): the front axle seen from the steering sensor (B3). [N/rad]
[[nodiscard]] double compliantFrontStiffness(double tyreStiffness,
                                             const SteeringComplianceSpec& steering);
// (B1)-(B5) at the loads (S6).
[[nodiscard]] StiffnessPrior buildStiffnessPrior(
    const Vehicle& vehicle, const StiffnessPriorConfig& config = StiffnessPriorConfig{});
// The same for the tractor alone at the loads (S37a): C2r, K_ar and the K_ar
// row and column of the covariance zero.
[[nodiscard]] StiffnessPrior buildTractorOnlyPrior(
    const Vehicle& vehicle, const StiffnessPriorConfig& config = StiffnessPriorConfig{});
// D_i = W_i / (g C_i) of the tyre model at the loads W1f, W1r, W2r; a zero
// semitrailer load gives a zero D2r. A load change carries a calibrated D_i by
// the ratio of these at the new and the old loads (S40). NaN where not
// computable (invalid config, tractor load <= 0, kappa <= 0).
[[nodiscard]] Vec3 priorSlipPerLateralAcceleration(
    const Vec3& loads, const StiffnessPriorConfig& config = StiffnessPriorConfig{});

// D = W / (g C), NaN where C is not finite and > 0. [rad s^2/m]
[[nodiscard]] Vec3 slipPerLateralAcceleration(const Vec3& loads, const Stiffness& stiffness);
// (S12): K_us = D1f - D1r, K_ar = D1r - D2r, l = D1r; alone (D1f - D1r, 0, D1r).
[[nodiscard]] Vec3 coordinatesFromStiffness(
    const Vec3& loads, const Stiffness& stiffness,
    VehicleConfiguration configuration = VehicleConfiguration::semitrailer);
// True when the D_i implied by the coordinates are finite and > 0 (alone D1f
// and D1r only).
[[nodiscard]] bool coordinatesAdmissible(
    const Vec3& coordinates, VehicleConfiguration configuration = VehicleConfiguration::semitrailer);
// Inverse of coordinatesFromStiffness (alone C2r = 0); NaN when the
// coordinates are not admissible.
[[nodiscard]] Stiffness stiffnessFromCoordinates(
    const Vec3& loads, const Vec3& coordinates,
    VehicleConfiguration configuration = VehicleConfiguration::semitrailer);
// dC / d(K_us, K_ar, l) with the semitrailer (S17): rows C1f, C1r, C2r; NaN
// when the coordinates are not admissible.
[[nodiscard]] Mat3 stiffnessJacobian(const Vec3& loads, const Vec3& coordinates);
// (S14) with the group terms (S13c); NaN unless every C is finite and > 0.
[[nodiscard]] EquivalentWheelbases equivalentWheelbases(const Vehicle& vehicle,
                                                        const Stiffness& stiffness);
// (S37c): L1 + lambda_1r^2 (1 + C1r / C1f) / L1; NaN unless C1f, C1r are
// finite and > 0. [m]
[[nodiscard]] double tractorOnlyEquivalentWheelbase(const Vehicle& vehicle,
                                                    const Stiffness& stiffness);

// ---- Generic numerics -----------------------------------------------------

namespace detail {

// Rows K_us, K_ar, l; columns D1f, D1r, D2r (S12).
inline constexpr Mat3 kSlipToCoordinates{{{1.0, -1.0, 0.0}, {0.0, 1.0, -1.0}, {0.0, 1.0, 0.0}}};

// xoshiro256** seeded through splitmix64: the same sequence on every
// toolchain, unlike the <random> distributions.
class Random {
public:
    explicit Random(std::uint64_t seed) {
        std::uint64_t mixer = seed;
        for (auto& word : state_) {
            word = splitMix(mixer);
        }
    }
    [[nodiscard]] std::uint64_t next() {
        const std::uint64_t result = rotateLeft(state_[1] * 5u, 7) * 9u;
        const std::uint64_t shifted = state_[1] << 17;
        state_[2] ^= state_[0];
        state_[3] ^= state_[1];
        state_[1] ^= state_[2];
        state_[0] ^= state_[3];
        state_[2] ^= shifted;
        state_[3] = rotateLeft(state_[3], 45);
        return result;
    }
    // Uniform on [0, 1) with 53 random bits.
    [[nodiscard]] double uniform() { return static_cast<double>(next() >> 11) * 0x1.0p-53; }
    [[nodiscard]] double uniform(double lower, double upper) {
        return lower + (upper - lower) * uniform();
    }

private:
    static std::uint64_t rotateLeft(std::uint64_t value, int shift) {
        return (value << shift) | (value >> (64 - shift));
    }
    static std::uint64_t splitMix(std::uint64_t& state) {
        state += 0x9e3779b97f4a7c15ULL;
        std::uint64_t z = state;
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }
    std::uint64_t state_[4]{};
};

// Taylor series with scaling and squaring: scaled to a row-sum norm <= 0.5,
// summed until the new term is below 1e-15, squared back.
template <std::size_t N>
[[nodiscard]] std::array<std::array<double, N>, N> matrixExponential(
    std::array<std::array<double, N>, N> value) {
    using Matrix = std::array<std::array<double, N>, N>;
    const auto product = [](const Matrix& lhs, const Matrix& rhs) {
        Matrix out{};
        for (std::size_t row = 0; row < N; ++row) {
            for (std::size_t k = 0; k < N; ++k) {
                for (std::size_t column = 0; column < N; ++column) {
                    out[row][column] += lhs[row][k] * rhs[k][column];
                }
            }
        }
        return out;
    };
    double norm = 0.0;
    for (const auto& row : value) {
        double rowSum = 0.0;
        for (const double element : row) {
            rowSum += std::abs(element);
        }
        norm = std::max(norm, rowSum);
    }
    int squarings = 0;
    if (norm > 0.5) {
        squarings = static_cast<int>(std::ceil(std::log2(norm / 0.5)));
        const double scale = std::ldexp(1.0, squarings);
        for (auto& row : value) {
            for (double& element : row) {
                element /= scale;
            }
        }
    }
    Matrix result{};
    Matrix term{};
    for (std::size_t i = 0; i < N; ++i) {
        result[i][i] = 1.0;
        term[i][i] = 1.0;
    }
    bool converged = false;
    for (std::size_t order = 1; order <= 40 && !converged; ++order) {
        term = product(term, value);
        double largest = 0.0;
        for (auto& row : term) {
            for (double& element : row) {
                element /= static_cast<double>(order);
                largest = std::max(largest, std::abs(element));
            }
        }
        for (std::size_t row = 0; row < N; ++row) {
            for (std::size_t column = 0; column < N; ++column) {
                result[row][column] += term[row][column];
            }
        }
        converged = largest < 1.0e-15;
    }
    for (int i = 0; i < squarings; ++i) {
        result = product(result, result);
    }
    return result;
}

// Gaussian elimination with partial pivoting; 0 when singular. det A_p of
// (K27) is the product of the four eigenvalues: positive when stable; it
// changes sign at the critical speed (S15).
[[nodiscard]] inline double determinant(const Mat4& a) {
    Mat4 m = a;
    double det = 1.0;
    bool singular = false;
    for (std::size_t c = 0; c < 4 && !singular; ++c) {
        std::size_t pivot = c;
        for (std::size_t r = c + 1; r < 4; ++r) {
            if (std::abs(m[r][c]) > std::abs(m[pivot][c])) {
                pivot = r;
            }
        }
        if (m[pivot][c] == 0.0) {
            singular = true;
        } else {
            if (pivot != c) {
                std::swap(m[c], m[pivot]);
                det = -det;
            }
            det *= m[c][c];
            for (std::size_t r = c + 1; r < 4; ++r) {
                const double f = m[r][c] / m[c][c];
                for (std::size_t j = c; j < 4; ++j) {
                    m[r][j] -= f * m[c][j];
                }
            }
        }
    }
    return singular ? 0.0 : det;
}

// Lower Cholesky factor of an n x n row-major matrix; false if a pivot is not
// strictly positive.
[[nodiscard]] inline bool choleskyFactor(const std::vector<double>& matrix, std::size_t n,
                                         std::vector<double>& lower) {
    lower.assign(n * n, 0.0);
    bool positive = true;
    for (std::size_t j = 0; j < n && positive; ++j) {
        double pivot = matrix[j * n + j];
        for (std::size_t k = 0; k < j; ++k) {
            pivot -= lower[j * n + k] * lower[j * n + k];
        }
        if (!(pivot > 0.0) || !std::isfinite(pivot)) {
            positive = false;
        } else {
            lower[j * n + j] = std::sqrt(pivot);
            for (std::size_t i = j + 1; i < n; ++i) {
                double value = matrix[i * n + j];
                for (std::size_t k = 0; k < j; ++k) {
                    value -= lower[i * n + k] * lower[j * n + k];
                }
                lower[i * n + j] = value / lower[j * n + j];
            }
        }
    }
    return positive;
}

// Solves L L^T x = rhs.
[[nodiscard]] inline std::vector<double> choleskySolve(const std::vector<double>& lower,
                                                       std::size_t n,
                                                       const std::vector<double>& rhs) {
    std::vector<double> y(n);
    for (std::size_t i = 0; i < n; ++i) {
        double value = rhs[i];
        for (std::size_t k = 0; k < i; ++k) {
            value -= lower[i * n + k] * y[k];
        }
        y[i] = value / lower[i * n + i];
    }
    std::vector<double> x(n);
    for (std::size_t ii = n; ii-- > 0;) {
        double value = y[ii];
        for (std::size_t k = ii + 1; k < n; ++k) {
            value -= lower[k * n + ii] * x[k];
        }
        x[ii] = value / lower[ii * n + ii];
    }
    return x;
}

// (L L^T)^-1, row-major, solved column by column.
[[nodiscard]] inline std::vector<double> choleskyInverse(const std::vector<double>& lower,
                                                         std::size_t n) {
    std::vector<double> inverse(n * n);
    for (std::size_t column = 0; column < n; ++column) {
        std::vector<double> unit(n, 0.0);
        unit[column] = 1.0;
        const auto solved = choleskySolve(lower, n, unit);
        for (std::size_t row = 0; row < n; ++row) {
            inverse[row * n + column] = solved[row];
        }
    }
    return inverse;
}

// Particle swarm (S33): constriction coefficients, ring topology (each
// particle follows the best personal best of itself and its two neighbours),
// velocity clamp, mirror reflection at the box, absolute stall criterion.
struct SwarmOptions {
    std::size_t particles{32};
    std::size_t iterations{150};
    std::size_t stallIterations{25};  // stop after this many iterations ...
    double stallTolerance{1.0};       // ... that lower the best cost by <= this
    double inertia{0.7298};
    double cognitive{1.49618};
    double social{1.49618};
    double velocityLimit{0.2};        // fraction of the box width
    std::uint64_t seed{7};
};

struct SwarmOutcome {
    std::vector<double> best;
    double bestCost{std::numeric_limits<double>::infinity()};
    std::size_t iterations{};
    std::vector<double> history;  // best cost after each iteration
};

// Minimizes cost over the box [lower, upper]; non-finite costs count as
// +infinity. Without particles or dimensions bestCost stays +infinity.
template <class Cost>
[[nodiscard]] SwarmOutcome particleSwarm(const Cost& cost, const std::vector<double>& lower,
                                         const std::vector<double>& upper,
                                         const SwarmOptions& options) {
    const std::size_t n = lower.size();
    const std::size_t count = options.particles;
    SwarmOutcome result;
    if (n > 0 && upper.size() == n && count > 0) {
        std::vector<double> width(n);
        for (std::size_t d = 0; d < n; ++d) {
            width[d] = upper[d] - lower[d];
        }
        Random random(options.seed);
        const auto evaluate = [&](const std::vector<double>& x) {
            const double value = cost(x);
            return std::isfinite(value) ? value : std::numeric_limits<double>::infinity();
        };
        std::vector<std::vector<double>> position(count, std::vector<double>(n));
        std::vector<std::vector<double>> velocity(count, std::vector<double>(n));
        for (std::size_t i = 0; i < count; ++i) {
            for (std::size_t d = 0; d < n; ++d) {
                position[i][d] = random.uniform(lower[d], upper[d]);
                velocity[i][d] = 0.1 * width[d] * random.uniform(-1.0, 1.0);
            }
        }
        auto personal = position;
        std::vector<double> personalCost(count);
        std::size_t bestIndex = 0;
        for (std::size_t i = 0; i < count; ++i) {
            personalCost[i] = evaluate(position[i]);
            if (personalCost[i] < personalCost[bestIndex]) {
                bestIndex = i;
            }
        }
        result.best = personal[bestIndex];
        result.bestCost = personalCost[bestIndex];
        const auto neighbourhoodBest = [&](std::size_t i) {
            const std::size_t left = (i + count - 1) % count;
            const std::size_t right = (i + 1) % count;
            std::size_t best = i;
            if (personalCost[left] < personalCost[best]) {
                best = left;
            }
            if (personalCost[right] < personalCost[best]) {
                best = right;
            }
            return best;
        };
        std::size_t stall = 0;
        for (std::size_t iteration = 0;
             iteration < options.iterations && stall < options.stallIterations; ++iteration) {
            const double previous = result.bestCost;
            std::vector<std::size_t> leader(count);
            for (std::size_t i = 0; i < count; ++i) {
                leader[i] = neighbourhoodBest(i);
            }
            for (std::size_t i = 0; i < count; ++i) {
                const auto& attractor = personal[leader[i]];
                for (std::size_t d = 0; d < n; ++d) {
                    const double r1 = random.uniform();
                    const double r2 = random.uniform();
                    double v = options.inertia * velocity[i][d] +
                               options.cognitive * r1 * (personal[i][d] - position[i][d]) +
                               options.social * r2 * (attractor[d] - position[i][d]);
                    const double limit = options.velocityLimit * width[d];
                    v = std::clamp(v, -limit, limit);
                    double x = position[i][d] + v;
                    if (x < lower[d]) {
                        x = std::min(lower[d] + (lower[d] - x), upper[d]);
                        v = -v;
                    } else if (x > upper[d]) {
                        x = std::max(upper[d] - (x - upper[d]), lower[d]);
                        v = -v;
                    }
                    position[i][d] = x;
                    velocity[i][d] = v;
                }
                const double value = evaluate(position[i]);
                if (value < personalCost[i]) {
                    personalCost[i] = value;
                    personal[i] = position[i];
                    if (value < result.bestCost) {
                        result.bestCost = value;
                        result.best = position[i];
                    }
                }
            }
            result.history.push_back(result.bestCost);
            result.iterations = iteration + 1;
            const double improvement = std::isfinite(previous)
                                           ? previous - result.bestCost
                                           : std::numeric_limits<double>::infinity();
            stall = improvement <= options.stallTolerance ? stall + 1 : 0;
        }
    }
    return result;
}

}  // namespace detail

// ---- Identifier -------------------------------------------------------------

class CorneringStiffnessIdentifier {
public:
    static constexpr double kGravity = kStiffnessGravity;  // [m/s^2]

    explicit CorneringStiffnessIdentifier(const Vehicle& vehicle, const Config& config = Config{})
        : vehicle_(vehicle), config_(config) {}
    // Tractor alone: theta = [ln C1f, ln C1r] on (S37b) with the yaw-rate and
    // accelerometer channels; d1, the semitrailer fields and the lidar packets
    // are not used and need not be valid.
    CorneringStiffnessIdentifier(const Vehicle& vehicle, VehicleConfiguration configuration,
                                 const Config& config = Config{})
        : vehicle_(vehicle), config_(config), configuration_(configuration) {}

    [[nodiscard]] VehicleConfiguration configuration() const { return configuration_; }

    // Empty when the vehicle and the configuration are usable.
    [[nodiscard]] std::string validationError() const;

    // The calibration of docs/5 chapter 6 (alone section 9.10).
    [[nodiscard]] Result identify(const std::vector<Segment>& segments) const;

    // J of (S31) on these segments; +infinity when the data are not usable or
    // the candidate is not admissible. Alone C2r and the delay are not used.
    [[nodiscard]] double criterion(const std::vector<Segment>& segments,
                                   const Stiffness& stiffness, double lidarDelay) const;

    // (K27) with the axle-group yaw damping (S13b), for checks against another
    // implementation of docs/1.
    [[nodiscard]] static LinearModel model(const Vehicle& vehicle, const Stiffness& stiffness,
                                           double speed);
    // (S37b) with the group term (S13b): the tractor rows of (K27) without the
    // hitch force. C2r and the semitrailer fields are not used.
    [[nodiscard]] static TractorLinearModel tractorModel(const Vehicle& vehicle,
                                                         const Stiffness& stiffness, double speed);

    // Static axle loads W1f, W1r, W2r of (S6) [N].
    [[nodiscard]] static std::array<double, 3> axleLoads(const Vehicle& vehicle);
    // (S37a): W1f, W1r of the tractor alone, W2r zero [N].
    [[nodiscard]] static Vec3 tractorOnlyAxleLoads(const Vehicle& vehicle);
    [[nodiscard]] static Vec3 axleLoads(const Vehicle& vehicle, VehicleConfiguration configuration);

    // Empty when the vehicle fields that `configuration` uses are finite and
    // physical; the axle loads are not checked.
    [[nodiscard]] static std::string vehicleError(const Vehicle& vehicle,
                                                  VehicleConfiguration configuration);

private:
    using Mat5 = std::array<std::array<double, 5>, 5>;

    // One segment after the lead-in offsets are removed (S24).
    struct PreparedSegment {
        std::vector<double> time;     // from the segment start [s]
        std::vector<double> speed;    // floored at minimumSpeed [m/s]
        std::vector<double> input;    // delta_m - delta0 [rad]
        std::vector<double> yawRate;  // r1_m - b_r [rad/s]
        std::vector<double> lateral;  // a_m [m/s^2]
        std::vector<double> arrival;  // lidar arrival from the start [s]
        std::vector<double> lidar;    // phi_m - phi0 [rad]
        double leadInSteering{};      // lead-in means [rad], [rad/s]
        double leadInYawRate{};
    };

    struct Prepared {
        bool ok{};
        std::string message;
        std::array<double, 3> loads{};
        double steeringOffset{};
        double yawRateBias{};
        double lidarOffset{};
        std::vector<PreparedSegment> segments;
        std::size_t slots{};
    };

    struct Evaluation {
        bool valid{};
        double cost{std::numeric_limits<double>::infinity()};
        std::array<double, 3> channelSquares{};  // sum e^2 / S per channel
        std::array<std::size_t, 3> channelCount{};
        double accelerometerScale{1.0};
        double accelerometerBias{};
        // When requested: errors and variances, yaw-rate samples, then lidar
        // packets, then accelerometer samples; per-segment channel sums.
        std::vector<double> errors;
        std::vector<double> variances;
        std::vector<std::array<double, 3>> segmentSquares;
        std::vector<std::array<std::size_t, 3>> segmentCounts;
    };

    struct SpeedModel {
        LinearModel continuous{};  // alone (S37b) in the first two rows
        Mat4 phi{};    // Phi_k of (S25)
        Vec4 gamma{};  // Gamma_k of (S25)
        bool stable{};
    };

    [[nodiscard]] bool tractorOnly() const {
        return configuration_ == VehicleConfiguration::tractorOnly;
    }
    [[nodiscard]] detail::SwarmOptions swarmOptions() const;
    [[nodiscard]] Prepared prepare(const std::vector<Segment>& segments) const;
    [[nodiscard]] Evaluation evaluate(const Prepared& data, const Stiffness& stiffness,
                                      double lidarDelay, bool keepErrors) const;
    [[nodiscard]] static std::string segmentError(const Segment& segment, std::size_t index,
                                                  bool checkLidar);

    Vehicle vehicle_{};
    Config config_{};
    VehicleConfiguration configuration_{VehicleConfiguration::semitrailer};
};

// ---- Implementation ---------------------------------------------------------

inline std::string Config::validationError() const {
    std::ostringstream errors;
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and > 0; ";
        }
    };
    const auto nonNegative = [&errors](double value, const char* name) {
        if (!(value >= 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and >= 0; ";
        }
    };
    positive(leadIn, "leadIn");
    positive(yawRateNoiseStd, "yawRateNoiseStd");
    positive(accelerationNoiseStd, "accelerationNoiseStd");
    positive(lidarNoiseStd, "lidarNoiseStd");
    nonNegative(lidarDelayJitterStd, "lidarDelayJitterStd");
    positive(maximumLidarDelay, "maximumLidarDelay");
    positive(minimumCoefficient, "minimumCoefficient");
    positive(minimumSpeed, "minimumSpeed");
    positive(stallTolerance, "stallTolerance");
    positive(velocityLimit, "velocityLimit");
    if (!(leadIn > maximumLidarDelay)) {
        errors << "leadIn must exceed maximumLidarDelay; ";
    }
    if (!estimateLidarDelay && !(lidarDelay >= 0.0 && lidarDelay <= maximumLidarDelay)) {
        errors << "lidarDelay must lie in [0, maximumLidarDelay]; ";
    }
    if (!std::isfinite(yawRateBias) || !std::isfinite(imuLeverArm)) {
        errors << "yawRateBias and imuLeverArm must be finite; ";
    }
    if (!(maximumCoefficient > minimumCoefficient) || !std::isfinite(maximumCoefficient)) {
        errors << "maximumCoefficient must be finite and > minimumCoefficient; ";
    }
    if (particles < 3 || swarmIterations == 0) {
        errors << "the swarm needs at least 3 particles and 1 iteration; ";
    }
    return errors.str();
}

inline std::string StiffnessPriorConfig::validationError() const {
    std::ostringstream errors;
    const auto checkAxle = [&errors](const TyreAxleSpec& spec, const char* name) {
        if (spec.tyres <= 0) {
            errors << name << ".tyres must be > 0; ";
        }
        if (!(spec.nominalTyreLoad > 0.0) || !std::isfinite(spec.nominalTyreLoad)) {
            errors << name << ".nominalTyreLoad must be finite and > 0; ";
        }
        if (!(spec.corneringCoefficient > 0.0) || !std::isfinite(spec.corneringCoefficient)) {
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

inline std::string CorneringStiffnessIdentifier::vehicleError(const Vehicle& vehicle,
                                                              VehicleConfiguration configuration) {
    std::ostringstream errors;
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and > 0; ";
        }
    };
    const auto nonNegative = [&errors](double value, const char* name) {
        if (!(value >= 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and >= 0; ";
        }
    };
    const bool coupled = configuration == VehicleConfiguration::semitrailer;
    positive(vehicle.m1, "m1");
    positive(vehicle.i1, "i1");
    positive(vehicle.a1, "a1");
    positive(vehicle.b1, "b1");
    if (coupled) {
        nonNegative(vehicle.d1, "d1");
        positive(vehicle.m2, "m2");
        positive(vehicle.i2, "i2");
        positive(vehicle.a2, "a2");
        positive(vehicle.b2, "b2");
    }
    nonNegative(vehicle.tractorRearGroupRadius, "tractorRearGroupRadius");
    if (coupled) {
        nonNegative(vehicle.semitrailerGroupRadius, "semitrailerGroupRadius");
    }
    return errors.str();
}

inline std::string CorneringStiffnessIdentifier::validationError() const {
    std::ostringstream errors;
    errors << vehicleError(vehicle_, configuration_) << config_.validationError();
    if (errors.str().empty()) {
        const auto loads = axleLoads(vehicle_, configuration_);
        if (!(loads[0] > 0.0) || !(loads[1] > 0.0) || (!tractorOnly() && !(loads[2] > 0.0))) {
            errors << (tractorOnly() ? "the static axle loads (S37a) must be positive; "
                                     : "the static axle loads (S6) must be positive; ");
        }
    }
    return errors.str();
}

inline std::array<double, 3> CorneringStiffnessIdentifier::axleLoads(const Vehicle& v) {
    const double tractorWheelbase = v.a1 + v.b1;
    const double semitrailerWheelbase = v.a2 + v.b2;
    const double kingpin = v.m2 * kGravity * v.b2 / semitrailerWheelbase;
    return {v.m1 * kGravity * v.b1 / tractorWheelbase +
                kingpin * (v.b1 - v.d1) / tractorWheelbase,
            v.m1 * kGravity * v.a1 / tractorWheelbase +
                kingpin * (v.a1 + v.d1) / tractorWheelbase,
            v.m2 * kGravity * v.a2 / semitrailerWheelbase};
}

inline Vec3 CorneringStiffnessIdentifier::tractorOnlyAxleLoads(const Vehicle& v) {
    const double tractorWheelbase = v.a1 + v.b1;
    return {v.m1 * kGravity * v.b1 / tractorWheelbase, v.m1 * kGravity * v.a1 / tractorWheelbase,
            0.0};
}

inline Vec3 CorneringStiffnessIdentifier::axleLoads(const Vehicle& vehicle,
                                                    VehicleConfiguration configuration) {
    return configuration == VehicleConfiguration::tractorOnly ? tractorOnlyAxleLoads(vehicle)
                                                              : axleLoads(vehicle);
}

// (K27) built from the redundant velocities q = [vy1, r1, vy2, r2] of the two
// bodies and the hitch constraint vy2 = vy1 - d1 r1 - a2 r2 + U phi (K11),
// which is algebraically the same as A_v = M_e^-1 K_e, a_phi = M_e^-1 k_phi,
// beta = M_e^-1 G_e of docs/1 (K17)-(K25). The group terms are (S13b).
inline LinearModel CorneringStiffnessIdentifier::model(const Vehicle& p, const Stiffness& c,
                                                       double speed) {
    const Vec4 inverseMass{1.0 / p.m1, 1.0 / p.i1, 1.0 / p.m2, 1.0 / p.i2};
    const Vec4 constraintGradient{1.0, -p.d1, -1.0, -p.a2};
    Vec4 weightedGradient{};
    double schur = 0.0;
    for (std::size_t i = 0; i < 4; ++i) {
        weightedGradient[i] = inverseMass[i] * constraintGradient[i];
        schur += constraintGradient[i] * weightedGradient[i];
    }
    Mat4 projection{};
    for (std::size_t row = 0; row < 4; ++row) {
        for (std::size_t column = 0; column < 4; ++column) {
            const double diagonal = row == column ? inverseMass[row] : 0.0;
            projection[row][column] =
                diagonal - weightedGradient[row] * weightedGradient[column] / schur;
        }
    }
    // Generalized forces f = l q + fDelta delta of the free bodies.
    Mat4 l{};
    l[0][0] = -(c.tractorFront + c.tractorRear) / speed;
    l[0][1] = (-p.a1 * c.tractorFront + p.b1 * c.tractorRear) / speed - p.m1 * speed;
    l[1][0] = (-p.a1 * c.tractorFront + p.b1 * c.tractorRear) / speed;
    const double tractorGroup =
        c.tractorRear * p.tractorRearGroupRadius * p.tractorRearGroupRadius;
    const double semitrailerGroup =
        c.semitrailer * p.semitrailerGroupRadius * p.semitrailerGroupRadius;
    l[1][1] = -(p.a1 * p.a1 * c.tractorFront + p.b1 * p.b1 * c.tractorRear + tractorGroup) / speed;
    l[2][2] = -c.semitrailer / speed;
    l[2][3] = p.b2 * c.semitrailer / speed - p.m2 * speed;
    l[3][2] = p.b2 * c.semitrailer / speed;
    l[3][3] = -(p.b2 * p.b2 * c.semitrailer + semitrailerGroup) / speed;
    const Vec4 fDelta{c.tractorFront, p.a1 * c.tractorFront, 0.0, 0.0};
    // g^T qDot = s^T q is the time derivative of the hitch constraint.
    const Vec4 s{0.0, -speed, 0.0, speed};
    Mat4 aRedundant{};
    Vec4 bRedundant{};
    for (std::size_t row = 0; row < 4; ++row) {
        for (std::size_t column = 0; column < 4; ++column) {
            for (std::size_t k = 0; k < 4; ++k) {
                aRedundant[row][column] += projection[row][k] * l[k][column];
            }
            aRedundant[row][column] += weightedGradient[row] * s[column] / schur;
        }
        for (std::size_t k = 0; k < 4; ++k) {
            bRedundant[row] += projection[row][k] * fDelta[k];
        }
    }
    // q = R x with x = [vy1, r1, r2, phi].
    Mat4 reconstruction{};
    reconstruction[0] = {1.0, 0.0, 0.0, 0.0};
    reconstruction[1] = {0.0, 1.0, 0.0, 0.0};
    reconstruction[2] = {1.0, -p.d1, -p.a2, speed};
    reconstruction[3] = {0.0, 0.0, 1.0, 0.0};
    LinearModel result;
    const std::array<std::size_t, 3> selectedRows{0, 1, 3};
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 4; ++column) {
            for (std::size_t k = 0; k < 4; ++k) {
                result.a[row][column] += aRedundant[selectedRows[row]][k] * reconstruction[k][column];
            }
        }
        result.b[row] = bRedundant[selectedRows[row]];
    }
    result.a[3] = {0.0, 1.0, -1.0, 0.0};  // phiDot = r1 - r2
    return result;
}

// m1 (vy1dot + U r1) = F1f + F1r, I1 r1dot = a1 F1f - b1 F1r - C1r lambda_1r^2
// r1 / U with the slip angles of (S1).
inline TractorLinearModel CorneringStiffnessIdentifier::tractorModel(const Vehicle& p,
                                                                     const Stiffness& c,
                                                                     double speed) {
    const double cornering = -p.a1 * c.tractorFront + p.b1 * c.tractorRear;
    const double tractorGroup =
        c.tractorRear * p.tractorRearGroupRadius * p.tractorRearGroupRadius;
    TractorLinearModel result;
    result.a[0][0] = -(c.tractorFront + c.tractorRear) / (p.m1 * speed);
    result.a[0][1] = cornering / (p.m1 * speed) - speed;
    result.a[1][0] = cornering / (p.i1 * speed);
    result.a[1][1] =
        -(p.a1 * p.a1 * c.tractorFront + p.b1 * p.b1 * c.tractorRear + tractorGroup) /
        (p.i1 * speed);
    result.b[0] = c.tractorFront / p.m1;
    result.b[1] = p.a1 * c.tractorFront / p.i1;
    return result;
}

inline detail::SwarmOptions CorneringStiffnessIdentifier::swarmOptions() const {
    detail::SwarmOptions options;
    options.particles = config_.particles;
    options.iterations = config_.swarmIterations;
    options.stallIterations = config_.stallIterations;
    options.stallTolerance = config_.stallTolerance;
    options.inertia = config_.inertia;
    options.cognitive = config_.cognitive;
    options.social = config_.social;
    options.velocityLimit = config_.velocityLimit;
    options.seed = config_.seed;
    return options;
}

inline std::string CorneringStiffnessIdentifier::segmentError(const Segment& segment,
                                                              std::size_t index, bool checkLidar) {
    std::ostringstream errors;
    if (segment.samples.size() < 2) {
        errors << "segment " << index << " needs at least two samples; ";
    }
    bool sampleIssue = false;
    for (std::size_t i = 0; i < segment.samples.size() && !sampleIssue; ++i) {
        const auto& s = segment.samples[i];
        if (!std::isfinite(s.time) || !std::isfinite(s.steering) || !std::isfinite(s.yawRate) ||
            !std::isfinite(s.speed) || !std::isfinite(s.lateralAcceleration)) {
            errors << "segment " << index << ", sample " << i << " is not finite; ";
            sampleIssue = true;
        } else if (!(s.speed > 0.0)) {
            errors << "segment " << index << ", sample " << i << " has speed <= 0; ";
            sampleIssue = true;
        } else if (i > 0 && !(s.time > segment.samples[i - 1].time)) {
            errors << "segment " << index << ": sample times must strictly increase at " << i
                   << "; ";
            sampleIssue = true;
        }
    }
    bool packetIssue = !checkLidar;
    for (std::size_t i = 0; i < segment.lidar.size() && !packetIssue; ++i) {
        if (!std::isfinite(segment.lidar[i].arrivalTime) ||
            !std::isfinite(segment.lidar[i].articulation)) {
            errors << "segment " << index << ", lidar packet " << i << " is not finite; ";
            packetIssue = true;
        }
    }
    return errors.str();
}

// Lead-in offsets (S22) and the data of (S24); the lidar packets kept are
// those whose scan instant lies inside the segment for every candidate delay.
// Alone the packets are not used.
inline CorneringStiffnessIdentifier::Prepared CorneringStiffnessIdentifier::prepare(
    const std::vector<Segment>& segments) const {
    const bool alone = tractorOnly();
    Prepared data;
    std::ostringstream errors;
    errors << validationError();
    if (segments.empty()) {
        errors << "no segments; ";
    }
    for (std::size_t s = 0; s < segments.size(); ++s) {
        errors << segmentError(segments[s], s, !alone);
    }
    std::vector<double> segmentSteering;
    std::vector<double> segmentYawRate;
    std::vector<std::size_t> segmentSamples;
    double steeringSum = 0.0;
    double yawRateSum = 0.0;
    double lidarSum = 0.0;
    std::size_t leadInSamples = 0;
    std::size_t leadInPackets = 0;
    if (errors.str().empty()) {
        for (const auto& segment : segments) {
            const double t0 = segment.samples.front().time;
            double steering = 0.0;
            double yawRate = 0.0;
            std::size_t count = 0;
            for (std::size_t k = 0;
                 k < segment.samples.size() && segment.samples[k].time - t0 <= config_.leadIn;
                 ++k) {
                steering += segment.samples[k].steering;
                yawRate += segment.samples[k].yawRate;
                ++count;
            }
            steeringSum += steering;
            yawRateSum += yawRate;
            leadInSamples += count;
            segmentSteering.push_back(steering / static_cast<double>(count));
            segmentYawRate.push_back(yawRate / static_cast<double>(count));
            for (std::size_t p = 0; p < segment.lidar.size() && !alone; ++p) {
                // Scanned inside the lead-in for every delay up to the maximum.
                const double t = segment.lidar[p].arrivalTime - t0;
                if (t >= config_.maximumLidarDelay && t <= config_.leadIn) {
                    lidarSum += segment.lidar[p].articulation;
                    ++leadInPackets;
                }
            }
        }
        if (!alone && leadInPackets == 0) {
            errors << "no lidar packet arrives inside the lead-ins after maximumLidarDelay; ";
        }
    }
    data.ok = errors.str().empty();
    data.message = errors.str();
    if (data.ok) {
        data.loads = axleLoads(vehicle_, configuration_);
        const double samples = static_cast<double>(leadInSamples);
        data.steeringOffset = steeringSum / samples;
        data.yawRateBias =
            config_.estimateYawRateBias ? yawRateSum / samples : config_.yawRateBias;
        data.lidarOffset = alone ? 0.0 : lidarSum / static_cast<double>(leadInPackets);
        for (std::size_t s = 0; s < segments.size(); ++s) {
            const auto& segment = segments[s];
            PreparedSegment out;
            const double t0 = segment.samples.front().time;
            const double end = segment.samples.back().time - t0;
            for (const auto& sample : segment.samples) {
                out.time.push_back(sample.time - t0);
                out.speed.push_back(std::max(sample.speed, config_.minimumSpeed));
                out.input.push_back(sample.steering - data.steeringOffset);
                out.yawRate.push_back(sample.yawRate - data.yawRateBias);
                out.lateral.push_back(sample.lateralAcceleration);
            }
            for (std::size_t p = 0; p < segment.lidar.size() && !alone; ++p) {
                const double t = segment.lidar[p].arrivalTime - t0;
                if (t >= config_.maximumLidarDelay && t <= end) {
                    out.arrival.push_back(t);
                    out.lidar.push_back(segment.lidar[p].articulation - data.lidarOffset);
                }
            }
            out.leadInSteering = segmentSteering[s];
            out.leadInYawRate = segmentYawRate[s];
            data.slots += out.yawRate.size() + out.arrival.size() +
                          (config_.useAccelerometer ? out.lateral.size() : 0);
            data.segments.push_back(std::move(out));
        }
    }
    return data;
}

// Open-loop simulation (S25), errors (S27)-(S29), accelerometer scale and bias
// in closed form (S30) and J of (S31) for one candidate. Alone (S37b) is
// embedded in the four-state structure, which keeps r2 and phi at zero.
inline CorneringStiffnessIdentifier::Evaluation CorneringStiffnessIdentifier::evaluate(
    const Prepared& data, const Stiffness& stiffness, double lidarDelay, bool keepErrors) const {
    // Beyond these the response has diverged (overflow guard behind det A_p).
    constexpr double kDivergedYawRate = 5.0;       // [rad/s]
    constexpr double kDivergedArticulation = 1.5;  // [rad]
    // (K27) and its step matrices are computed in 0.01 m/s speed bins.
    constexpr double kSpeedBin = 0.01;  // [m/s]
    const bool alone = tractorOnly();
    const std::size_t states = alone ? 2 : 4;
    Evaluation result;
    bool admissible = data.ok && stiffness.tractorFront > 0.0 && stiffness.tractorRear > 0.0 &&
                      (alone ? std::isfinite(stiffness.tractorFront) &&
                                   std::isfinite(stiffness.tractorRear)
                             : stiffness.semitrailer > 0.0 && std::isfinite(lidarDelay));
    bool unstable = false;
    std::map<std::pair<long long, long long>, SpeedModel> cache;
    const auto modelFor = [&](double speed, double step) -> const SpeedModel& {
        const std::pair<long long, long long> key{std::llround(speed / kSpeedBin),
                                                  std::llround(step * 1.0e6)};
        auto it = cache.find(key);
        if (it == cache.end()) {
            SpeedModel entry;
            const double binSpeed = static_cast<double>(key.first) * kSpeedBin;
            if (alone) {
                const auto tractor = tractorModel(vehicle_, stiffness, binSpeed);
                for (std::size_t row = 0; row < 2; ++row) {
                    entry.continuous.a[row][0] = tractor.a[row][0];
                    entry.continuous.a[row][1] = tractor.a[row][1];
                    entry.continuous.b[row] = tractor.b[row];
                }
                // The trace is negative, so det > 0 is stability; it changes
                // sign at the tractor's critical speed.
                entry.stable =
                    tractor.a[0][0] * tractor.a[1][1] - tractor.a[0][1] * tractor.a[1][0] > 0.0;
            } else {
                entry.continuous = model(vehicle_, stiffness, binSpeed);
                entry.stable = detail::determinant(entry.continuous.a) > 0.0;
            }
            Mat5 generator{};
            for (std::size_t row = 0; row < 4; ++row) {
                for (std::size_t column = 0; column < 4; ++column) {
                    generator[row][column] = entry.continuous.a[row][column] * step;
                }
                generator[row][4] = entry.continuous.b[row] * step;
            }
            const auto zoh = detail::matrixExponential(generator);  // (S26)
            for (std::size_t row = 0; row < 4; ++row) {
                for (std::size_t column = 0; column < 4; ++column) {
                    entry.phi[row][column] = zoh[row][column];
                }
                entry.gamma[row] = zoh[row][4];
            }
            it = cache.emplace(key, entry).first;
        }
        unstable = unstable || !it->second.stable;
        return it->second;
    };

    const double yawVariance = config_.yawRateNoiseStd * config_.yawRateNoiseStd;
    const double accelerationVariance = config_.accelerationNoiseStd * config_.accelerationNoiseStd;
    const double lidarVariance = config_.lidarNoiseStd * config_.lidarNoiseStd;
    const double jitterVariance = config_.lidarDelayJitterStd * config_.lidarDelayJitterStd;
    std::vector<double> yawErrors;
    std::vector<double> lidarErrors;
    std::vector<double> lidarVariances;
    std::vector<double> predicted;
    std::vector<double> measured;
    std::array<std::vector<std::size_t>, 3> segmentOf;
    for (std::size_t s = 0; s < data.segments.size() && admissible; ++s) {
        const auto& segment = data.segments[s];
        const std::size_t n = segment.time.size();
        std::vector<double> articulation(n);
        std::vector<double> articulationRate(n);
        Vec4 x{};  // (S24): straight-line equilibrium at the segment start
        for (std::size_t k = 0; k < n && admissible; ++k) {
            const double step = k + 1 < n ? segment.time[k + 1] - segment.time[k]
                                          : segment.time[k] - segment.time[k - 1];
            yawErrors.push_back(segment.yawRate[k] - x[1]);  // (S27)
            if (config_.useAccelerometer) {
                // (S29): vy1dot + U r1 + x_imu r1dot from the rows of (K27).
                const auto& at = modelFor(segment.speed[k], step).continuous;
                const double arm = config_.imuLeverArm;
                double lateral = (at.b[0] + arm * at.b[1]) * segment.input[k];
                for (std::size_t j = 0; j < states; ++j) {
                    lateral += (at.a[0][j] + arm * at.a[1][j]) * x[j];
                }
                predicted.push_back(lateral + segment.speed[k] * x[1]);
                measured.push_back(segment.lateral[k]);
            }
            articulation[k] = x[3];
            articulationRate[k] = x[1] - x[2];
            if (k + 1 < n) {
                // (S25): interval means of the speed and of the input.
                const auto& interval = modelFor(0.5 * (segment.speed[k] + segment.speed[k + 1]), step);
                const double input = 0.5 * (segment.input[k] + segment.input[k + 1]);
                Vec4 next{};
                for (std::size_t row = 0; row < 4; ++row) {
                    for (std::size_t column = 0; column < 4; ++column) {
                        next[row] += interval.phi[row][column] * x[column];
                    }
                }
                for (std::size_t j = 0; j < 4; ++j) {
                    next[j] += interval.gamma[j] * input;
                }
                x = next;
                admissible = !unstable && std::abs(x[1]) < kDivergedYawRate &&
                             std::abs(x[3]) < kDivergedArticulation;
            }
        }
        for (std::size_t p = 0; p < segment.arrival.size() && admissible; ++p) {
            // (S28): interpolated at the nominal scan instant.
            const double scan = segment.arrival[p] - lidarDelay;
            const auto after = std::upper_bound(segment.time.begin(), segment.time.end(), scan);
            std::size_t k = after == segment.time.begin()
                                ? 0
                                : static_cast<std::size_t>(after - segment.time.begin()) - 1;
            k = std::min(k, n - 2);
            const double w = std::clamp(
                (scan - segment.time[k]) / (segment.time[k + 1] - segment.time[k]), 0.0, 1.0);
            const double phi = articulation[k] + w * (articulation[k + 1] - articulation[k]);
            const double rate =
                articulationRate[k] + w * (articulationRate[k + 1] - articulationRate[k]);
            lidarErrors.push_back(segment.lidar[p] - phi);
            lidarVariances.push_back(lidarVariance + jitterVariance * rate * rate);
        }
        if (keepErrors) {
            segmentOf[0].insert(segmentOf[0].end(), n, s);
            segmentOf[1].insert(segmentOf[1].end(), segment.arrival.size(), s);
            if (config_.useAccelerometer) {
                segmentOf[2].insert(segmentOf[2].end(), n, s);
            }
        }
    }
    admissible = admissible && !unstable;

    if (admissible) {
        std::vector<double> accelerationErrors;
        if (config_.useAccelerometer && !predicted.empty()) {
            // (S30): scale and bias by least squares.
            double count = 0.0;
            double sp = 0.0;
            double spp = 0.0;
            double sm = 0.0;
            double smp = 0.0;
            for (std::size_t i = 0; i < predicted.size(); ++i) {
                count += 1.0;
                sp += predicted[i];
                spp += predicted[i] * predicted[i];
                sm += measured[i];
                smp += measured[i] * predicted[i];
            }
            const double det = count * spp - sp * sp;
            if (det > 1.0e-12 * count * count) {
                result.accelerometerScale = (count * smp - sp * sm) / det;
                result.accelerometerBias = (spp * sm - sp * smp) / det;
            } else {
                result.accelerometerScale = 1.0;
                result.accelerometerBias = (sm - sp) / count;
            }
            accelerationErrors.resize(predicted.size());
            for (std::size_t i = 0; i < predicted.size(); ++i) {
                accelerationErrors[i] =
                    measured[i] - (result.accelerometerScale * predicted[i] + result.accelerometerBias);
            }
        }
        // (S31): sum of e^2 / S + ln S per channel.
        const std::array<const std::vector<double>*, 3> channelErrors{&yawErrors, &lidarErrors,
                                                                       &accelerationErrors};
        const auto variance = [&](std::size_t c, std::size_t m) {
            return c == 0 ? yawVariance : c == 1 ? lidarVariances[m] : accelerationVariance;
        };
        std::array<double, 3> channelCost{};
        for (std::size_t c = 0; c < 3; ++c) {
            const auto& errors = *channelErrors[c];
            for (std::size_t m = 0; m < errors.size(); ++m) {
                const double v = variance(c, m);
                const double e = errors[m];
                channelCost[c] += e * e / v + std::log(v);
            }
        }
        result.cost = channelCost[0] + channelCost[1] + channelCost[2];
        result.valid = std::isfinite(result.cost);
        if (keepErrors) {
            result.errors.reserve(data.slots);
            result.variances.reserve(data.slots);
            result.segmentSquares.assign(data.segments.size(), {});
            result.segmentCounts.assign(data.segments.size(), {});
        }
        for (std::size_t c = 0; c < 3; ++c) {
            const auto& errors = *channelErrors[c];
            result.channelCount[c] = errors.size();
            for (std::size_t m = 0; m < errors.size(); ++m) {
                const double e = errors[m];
                const double v = variance(c, m);
                result.channelSquares[c] += e * e / v;
                if (keepErrors) {
                    result.errors.push_back(e);
                    result.variances.push_back(v);
                    result.segmentSquares[segmentOf[c][m]][c] += e * e / v;
                    ++result.segmentCounts[segmentOf[c][m]][c];
                }
            }
        }
    }
    if (!result.valid) {
        result = Evaluation{};
    }
    return result;
}

inline double CorneringStiffnessIdentifier::criterion(const std::vector<Segment>& segments,
                                                      const Stiffness& stiffness,
                                                      double lidarDelay) const {
    const auto data = prepare(segments);
    const auto e = evaluate(data, stiffness, lidarDelay, false);
    return e.valid ? e.cost : std::numeric_limits<double>::infinity();
}

inline Result CorneringStiffnessIdentifier::identify(const std::vector<Segment>& segments) const {
    Result result;
    const Prepared data = prepare(segments);
    result.message = data.message;
    const bool alone = tractorOnly();
    const std::size_t axles = alone ? 2 : 3;
    const std::size_t n = alone ? 2 : config_.estimateLidarDelay ? 4 : 3;
    std::vector<double> lower(n);
    std::vector<double> upper(n);
    for (std::size_t i = 0; i < axles; ++i) {
        // (S32): physical box of the axle coefficient C / W.
        lower[i] = std::log(config_.minimumCoefficient * data.loads[i]);
        upper[i] = std::log(config_.maximumCoefficient * data.loads[i]);
    }
    if (n == 4) {
        lower[3] = 0.0;
        upper[3] = config_.maximumLidarDelay;
    }
    const auto stiffnessOf = [alone](const std::vector<double>& t) {
        return Stiffness{std::exp(t[0]), std::exp(t[1]), alone ? 0.0 : std::exp(t[2])};
    };
    const auto delayOf = [this, n](const std::vector<double>& t) {
        return n == 4 ? t[3] : tractorOnly() ? 0.0 : config_.lidarDelay;
    };
    const auto cost = [&](const std::vector<double>& t) {
        ++result.evaluations;
        const auto e = evaluate(data, stiffnessOf(t), delayOf(t), false);
        return e.valid ? e.cost : std::numeric_limits<double>::infinity();
    };
    // Forward-difference sensitivities of every error (0.1 % in ln C, 1 ms in
    // the delay; inward at the upper bound).
    const auto sensitivities = [&](const std::vector<double>& t, const Evaluation& at,
                                   std::vector<std::vector<double>>& out) {
        out.assign(n, {});
        bool usable = true;
        for (std::size_t j = 0; j < n && usable; ++j) {
            double step = 1.0e-3;
            auto shifted = t;
            if (shifted[j] + step > upper[j]) {
                step = -step;
            }
            shifted[j] += step;
            const auto e = evaluate(data, stiffnessOf(shifted), delayOf(shifted), true);
            ++result.evaluations;
            usable = e.valid && e.errors.size() == at.errors.size();
            if (usable) {
                out[j].resize(at.errors.size());
                for (std::size_t m = 0; m < at.errors.size(); ++m) {
                    out[j][m] = (e.errors[m] - at.errors[m]) / step;
                }
            }
        }
        return usable;
    };
    // Information sum g g^T / V (row-major n x n) and gradient sum g e / V.
    const auto normalEquations = [&](const Evaluation& at,
                                     const std::vector<std::vector<double>>& g,
                                     std::vector<double>& information, std::vector<double>& gradient) {
        information.assign(n * n, 0.0);
        gradient.assign(n, 0.0);
        for (std::size_t m = 0; m < at.errors.size(); ++m) {
            for (std::size_t i = 0; i < n; ++i) {
                gradient[i] += g[i][m] * at.errors[m] / at.variances[m];
                for (std::size_t j = 0; j < n; ++j) {
                    information[i * n + j] += g[i][m] * g[j][m] / at.variances[m];
                }
            }
        }
    };

    if (data.ok) {
        const auto found = detail::particleSwarm(cost, lower, upper, swarmOptions());
        result.iterations = found.iterations;
        result.swarmHistory = found.history;
        result.swarmCost = found.bestCost;
        result.ok = std::isfinite(found.bestCost);
        if (!result.ok) {
            result.message = "no admissible stiffness in the search box";
        }
        std::vector<double> best = found.best;
        double bestCost = found.bestCost;
        // (S33a): Gauss-Newton steps with Marquardt damping, each kept only
        // if it lowers J.
        double damping = 1.0e-3;
        bool refining = result.ok;
        for (std::size_t iteration = 0; iteration < config_.refinementIterations && refining;
             ++iteration) {
            const auto at = evaluate(data, stiffnessOf(best), delayOf(best), true);
            ++result.evaluations;
            std::vector<std::vector<double>> g;
            refining = at.valid && sensitivities(best, at, g);
            if (refining) {
                std::vector<double> information;
                std::vector<double> gradient;
                normalEquations(at, g, information, gradient);
                bool accepted = false;
                double decrease = 0.0;
                for (int attempt = 0; attempt < 8 && !accepted; ++attempt) {
                    std::vector<double> damped = information;
                    for (std::size_t i = 0; i < n; ++i) {
                        damped[i * n + i] *= 1.0 + damping;
                    }
                    std::vector<double> factor;
                    if (!detail::choleskyFactor(damped, n, factor)) {
                        damping *= 10.0;
                    } else {
                        std::vector<double> rhs(n);
                        for (std::size_t i = 0; i < n; ++i) {
                            rhs[i] = -gradient[i];
                        }
                        const auto step = detail::choleskySolve(factor, n, rhs);
                        auto trial = best;
                        for (std::size_t i = 0; i < n; ++i) {
                            trial[i] = std::clamp(best[i] + step[i], lower[i], upper[i]);
                        }
                        const double trialCost = cost(trial);
                        if (trialCost < bestCost) {
                            decrease = bestCost - trialCost;
                            best = trial;
                            bestCost = trialCost;
                            damping = std::max(0.1 * damping, 1.0e-9);
                            accepted = true;
                            ++result.refinementSteps;
                        } else {
                            damping *= 10.0;
                        }
                    }
                }
                // A decrease of 1e-6 in -2 ln L has no statistical meaning.
                refining = accepted && decrease >= 1.0e-6;
            }
        }

        if (result.ok) {
            result.stiffness = stiffnessOf(best);
            result.lidarDelay = delayOf(best);
            result.steeringOffset = data.steeringOffset;
            result.yawRateBias = data.yawRateBias;
            result.lidarOffset = data.lidarOffset;
            const auto base = evaluate(data, result.stiffness, result.lidarDelay, true);
            ++result.evaluations;
            result.cost = base.cost;
            result.accelerometerScale = base.accelerometerScale;
            result.accelerometerBias = base.accelerometerBias;
            for (std::size_t c = 0; c < 3; ++c) {
                result.normalizedResidual[c] =
                    base.channelCount[c] > 0
                        ? std::sqrt(base.channelSquares[c] / static_cast<double>(base.channelCount[c]))
                        : 0.0;
            }
            result.segments.resize(data.segments.size());
            for (std::size_t s = 0; s < data.segments.size(); ++s) {
                auto& out = result.segments[s];
                for (std::size_t c = 0; c < 3; ++c) {
                    const auto counted = base.segmentCounts[s][c];
                    out.normalizedResidual[c] =
                        counted > 0
                            ? std::sqrt(base.segmentSquares[s][c] / static_cast<double>(counted))
                            : 0.0;
                }
                out.leadInSteering = data.segments[s].leadInSteering - result.steeringOffset;
                out.leadInYawRate = data.segments[s].leadInYawRate - result.yawRateBias;
            }
            // (S12): D_i = W_i / (g C_i); K_us = D1f - D1r, K_ar = D1r - D2r, l = D1r.
            const std::array<double, 3> d{
                data.loads[0] / (kGravity * result.stiffness.tractorFront),
                data.loads[1] / (kGravity * result.stiffness.tractorRear),
                alone ? 0.0 : data.loads[2] / (kGravity * result.stiffness.semitrailer)};
            const double pi[3][3] = {{1.0, -1.0, 0.0}, {0.0, 1.0, -1.0}, {0.0, 1.0, 0.0}};
            if (alone) {
                result.coordinates = {d[0] - d[1], 0.0, d[1]};
            } else {
                for (std::size_t i = 0; i < 3; ++i) {
                    double sum = 0.0;
                    for (std::size_t k = 0; k < 3; ++k) {
                        sum += pi[i][k] * d[k];
                    }
                    result.coordinates[i] = sum;
                }
            }
            // (S34)-(S35): Gauss-Newton covariance of theta, mapped to (K_us, K_ar, l).
            const double nan = std::numeric_limits<double>::quiet_NaN();
            result.relativeStd = {nan, nan, nan};
            result.lidarDelayStd = n == 4 ? nan : 0.0;
            for (auto& row : result.coordinateCovariance) {
                row = {nan, nan, nan};
            }
            std::vector<std::vector<double>> g;
            if (base.valid && sensitivities(best, base, g)) {
                std::vector<double> information;
                std::vector<double> gradient;
                normalEquations(base, g, information, gradient);
                std::vector<double> factor;
                if (detail::choleskyFactor(information, n, factor)) {
                    const auto covariance = detail::choleskyInverse(factor, n);
                    for (std::size_t i = 0; i < axles; ++i) {
                        result.relativeStd[i] = std::sqrt(covariance[i * n + i]);
                    }
                    if (n == 4) {
                        result.lidarDelayStd = std::sqrt(covariance[3 * n + 3]);
                    }
                    if (alone) {
                        // delta D_i = -D_i delta ln C_i; (K_us, l) = (D1f - D1r, D1r).
                        const double vf = d[0] * d[0] * covariance[0];
                        const double vr = d[1] * d[1] * covariance[n + 1];
                        const double cfr = d[0] * d[1] * covariance[1];
                        result.coordinateCovariance[0][0] = vf - 2.0 * cfr + vr;
                        result.coordinateCovariance[0][2] = cfr - vr;
                        result.coordinateCovariance[2][0] = cfr - vr;
                        result.coordinateCovariance[2][2] = vr;
                    } else {
                        // delta D_i = -D_i delta ln C_i, then k = Pi D.
                        Mat3 covarianceD{};
                        for (std::size_t i = 0; i < 3; ++i) {
                            for (std::size_t j = 0; j < 3; ++j) {
                                covarianceD[i][j] = d[i] * d[j] * covariance[i * n + j];
                            }
                        }
                        for (std::size_t i = 0; i < 3; ++i) {
                            for (std::size_t j = 0; j < 3; ++j) {
                                double sum = 0.0;
                                for (std::size_t a = 0; a < 3; ++a) {
                                    for (std::size_t b = 0; b < 3; ++b) {
                                        sum += pi[i][a] * covarianceD[a][b] * pi[j][b];
                                    }
                                }
                                result.coordinateCovariance[i][j] = sum;
                            }
                        }
                    }
                }
            }
        }
    }
    return result;
}

// ---- Prior and coordinates --------------------------------------------------

inline double tyreCorneringStiffness(const TyreAxleSpec& spec, double tyreLoad) {
    const double ratio = tyreLoad / spec.nominalTyreLoad;
    const double coefficient =
        spec.corneringCoefficient * (1.0 + spec.loadSensitivity * (ratio - 1.0));
    return coefficient > 0.0 ? coefficient * tyreLoad : std::numeric_limits<double>::quiet_NaN();
}

inline double axleCorneringStiffness(const TyreAxleSpec& spec, double axleLoad) {
    const double tyres = static_cast<double>(spec.tyres);
    return axleLoad > 0.0 && std::isfinite(axleLoad)
               ? tyres * tyreCorneringStiffness(spec, axleLoad / tyres)
               : std::numeric_limits<double>::quiet_NaN();
}

inline double compliantFrontStiffness(double tyreStiffness,
                                      const SteeringComplianceSpec& steering) {
    return steering.steeringStiffness > 0.0
               ? tyreStiffness /
                     (1.0 + tyreStiffness * steering.totalTrail / steering.steeringStiffness)
               : tyreStiffness;
}

inline StiffnessPrior buildStiffnessPrior(const Vehicle& vehicle,
                                          const StiffnessPriorConfig& config) {
    StiffnessPrior prior;
    std::ostringstream errors;
    errors << config.validationError()
           << CorneringStiffnessIdentifier::vehicleError(vehicle, VehicleConfiguration::semitrailer);
    if (errors.str().empty()) {
        prior.loads = CorneringStiffnessIdentifier::axleLoads(vehicle);
        if (!(prior.loads[0] > 0.0) || !(prior.loads[1] > 0.0) || !(prior.loads[2] > 0.0)) {
            errors << "the static axle loads (S6) must be positive; ";
        } else {
            prior.stiffness.tractorFront = compliantFrontStiffness(
                axleCorneringStiffness(config.tractorFront, prior.loads[0]), config.steering);
            prior.stiffness.tractorRear = axleCorneringStiffness(config.tractorRear, prior.loads[1]);
            prior.stiffness.semitrailer = axleCorneringStiffness(config.semitrailer, prior.loads[2]);
            if (!(prior.stiffness.tractorFront > 0.0) || !(prior.stiffness.tractorRear > 0.0) ||
                !(prior.stiffness.semitrailer > 0.0)) {
                errors << "load sensitivity drives a cornering coefficient non-positive; ";
            }
        }
    }
    if (errors.str().empty()) {
        prior.coordinates = coordinatesFromStiffness(prior.loads, prior.stiffness);
        // Var(ln C_i) = s^2 and dD_i / d(ln C_i) = -D_i, so Cov(D) = diag(D_i^2 s^2);
        // then Cov(k) = T Cov(D) T^T (B5).
        const auto slip = slipPerLateralAcceleration(prior.loads, prior.stiffness);
        const double variance = config.relativeStd * config.relativeStd;
        const auto& t = detail::kSlipToCoordinates;
        for (std::size_t row = 0; row < 3; ++row) {
            for (std::size_t column = 0; column < 3; ++column) {
                double sum = 0.0;
                for (std::size_t k = 0; k < 3; ++k) {
                    sum += t[row][k] * t[column][k] * slip[k] * slip[k] * variance;
                }
                prior.coordinateCovariance[row][column] = sum;
            }
        }
    } else {
        prior = StiffnessPrior{};
    }
    prior.message = errors.str();
    prior.ok = prior.message.empty();
    return prior;
}

inline StiffnessPrior buildTractorOnlyPrior(const Vehicle& vehicle,
                                            const StiffnessPriorConfig& config) {
    StiffnessPrior prior;
    std::ostringstream errors;
    errors << config.validationError()
           << CorneringStiffnessIdentifier::vehicleError(vehicle, VehicleConfiguration::tractorOnly);
    if (errors.str().empty()) {
        prior.loads = CorneringStiffnessIdentifier::tractorOnlyAxleLoads(vehicle);
        prior.stiffness.tractorFront = compliantFrontStiffness(
            axleCorneringStiffness(config.tractorFront, prior.loads[0]), config.steering);
        prior.stiffness.tractorRear = axleCorneringStiffness(config.tractorRear, prior.loads[1]);
        if (!(prior.stiffness.tractorFront > 0.0) || !(prior.stiffness.tractorRear > 0.0)) {
            errors << "load sensitivity drives a cornering coefficient non-positive; ";
        }
    }
    if (errors.str().empty()) {
        const double front =
            prior.loads[0] / (kStiffnessGravity * prior.stiffness.tractorFront);
        const double rear = prior.loads[1] / (kStiffnessGravity * prior.stiffness.tractorRear);
        prior.coordinates = {front - rear, 0.0, rear};
        // (K_us, l) = (D1f - D1r, D1r) with Cov(D) = diag(D_i^2 s^2).
        const double variance = config.relativeStd * config.relativeStd;
        prior.coordinateCovariance[0][0] = (front * front + rear * rear) * variance;
        prior.coordinateCovariance[0][2] = -rear * rear * variance;
        prior.coordinateCovariance[2][0] = -rear * rear * variance;
        prior.coordinateCovariance[2][2] = rear * rear * variance;
    } else {
        prior = StiffnessPrior{};
    }
    prior.message = errors.str();
    prior.ok = prior.message.empty();
    return prior;
}

inline Vec3 priorSlipPerLateralAcceleration(const Vec3& loads,
                                            const StiffnessPriorConfig& config) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    Vec3 slip{nan, nan, nan};
    if (config.validationError().empty()) {
        slip[0] = loads[0] /
                  (kStiffnessGravity *
                   compliantFrontStiffness(axleCorneringStiffness(config.tractorFront, loads[0]),
                                           config.steering));
        slip[1] = loads[1] /
                  (kStiffnessGravity * axleCorneringStiffness(config.tractorRear, loads[1]));
        slip[2] = loads[2] > 0.0
                      ? loads[2] / (kStiffnessGravity *
                                    axleCorneringStiffness(config.semitrailer, loads[2]))
                      : 0.0;
    }
    return slip;
}

inline Vec3 slipPerLateralAcceleration(const Vec3& loads, const Stiffness& stiffness) {
    const auto slip = [](double load, double c) {
        return c > 0.0 && std::isfinite(c) ? load / (kStiffnessGravity * c)
                                           : std::numeric_limits<double>::quiet_NaN();
    };
    return {slip(loads[0], stiffness.tractorFront), slip(loads[1], stiffness.tractorRear),
            slip(loads[2], stiffness.semitrailer)};
}

inline Vec3 coordinatesFromStiffness(const Vec3& loads, const Stiffness& stiffness,
                                     VehicleConfiguration configuration) {
    const auto d = slipPerLateralAcceleration(loads, stiffness);
    Vec3 coordinates{d[0] - d[1], 0.0, d[1]};
    if (configuration == VehicleConfiguration::semitrailer) {
        for (std::size_t row = 0; row < 3; ++row) {
            double sum = 0.0;
            for (std::size_t column = 0; column < 3; ++column) {
                sum += detail::kSlipToCoordinates[row][column] * d[column];
            }
            coordinates[row] = sum;
        }
    }
    return coordinates;
}

inline bool coordinatesAdmissible(const Vec3& coordinates, VehicleConfiguration configuration) {
    const double front = coordinates[0] + coordinates[2];
    const double rear = coordinates[2];
    const double semitrailer = coordinates[2] - coordinates[1];
    return configuration == VehicleConfiguration::tractorOnly
               ? front > 0.0 && rear > 0.0 && std::isfinite(front) && std::isfinite(rear)
               : front > 0.0 && rear > 0.0 && semitrailer > 0.0 && std::isfinite(front) &&
                     std::isfinite(semitrailer);
}

inline Stiffness stiffnessFromCoordinates(const Vec3& loads, const Vec3& coordinates,
                                          VehicleConfiguration configuration) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    Stiffness stiffness{nan, nan, nan};
    if (coordinatesAdmissible(coordinates, configuration)) {
        const double front = coordinates[0] + coordinates[2];
        const double rear = coordinates[2];
        const double semitrailer = coordinates[2] - coordinates[1];
        stiffness.tractorFront = loads[0] / (kStiffnessGravity * front);
        stiffness.tractorRear = loads[1] / (kStiffnessGravity * rear);
        stiffness.semitrailer = configuration == VehicleConfiguration::tractorOnly
                                    ? 0.0
                                    : loads[2] / (kStiffnessGravity * semitrailer);
    }
    return stiffness;
}

inline Mat3 stiffnessJacobian(const Vec3& loads, const Vec3& coordinates) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    Mat3 jacobian{{{nan, nan, nan}, {nan, nan, nan}, {nan, nan, nan}}};
    if (coordinatesAdmissible(coordinates)) {
        const auto stiffness = stiffnessFromCoordinates(loads, coordinates);
        const double front = coordinates[0] + coordinates[2];
        const double rear = coordinates[2];
        const double semitrailer = coordinates[2] - coordinates[1];
        // dC_i / dD_i = -C_i / D_i; dD / d(K_us, K_ar, l) has rows
        // D1f: [1, 0, 1], D1r: [0, 0, 1], D2r: [0, -1, 1].
        const double gFront = -stiffness.tractorFront / front;
        const double gRear = -stiffness.tractorRear / rear;
        const double gSemitrailer = -stiffness.semitrailer / semitrailer;
        jacobian = {{{gFront, 0.0, gFront}, {0.0, 0.0, gRear}, {0.0, -gSemitrailer, gSemitrailer}}};
    }
    return jacobian;
}

inline EquivalentWheelbases equivalentWheelbases(const Vehicle& p, const Stiffness& c) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EquivalentWheelbases result{nan, nan};
    const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
    if (positive(c.tractorFront) && positive(c.tractorRear) && positive(c.semitrailer)) {
        const double tractorWheelbase = p.a1 + p.b1;
        const double semitrailerWheelbase = p.a2 + p.b2;
        const double offset = p.b1 - p.d1;
        const double tractorGroup =
            c.tractorRear * p.tractorRearGroupRadius * p.tractorRearGroupRadius;
        const double semitrailerGroup =
            c.semitrailer * p.semitrailerGroupRadius * p.semitrailerGroupRadius;
        // (S13c): the group moments add curvature-proportional parts to the
        // steady axle forces, F_i = (W_i / g) ay + c_i r / U.
        const double frontExtra =
            (offset * semitrailerGroup / semitrailerWheelbase + tractorGroup) / tractorWheelbase;
        const double rearExtra =
            ((p.a1 + p.d1) * semitrailerGroup / semitrailerWheelbase - tractorGroup) /
            tractorWheelbase;
        const double semitrailerExtra = -semitrailerGroup / semitrailerWheelbase;
        result.tractor = tractorWheelbase + frontExtra / c.tractorFront - rearExtra / c.tractorRear;
        result.articulation = semitrailerWheelbase - offset + rearExtra / c.tractorRear -
                              semitrailerExtra / c.semitrailer;
    }
    return result;
}

inline double tractorOnlyEquivalentWheelbase(const Vehicle& p, const Stiffness& c) {
    const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
    const double tractorWheelbase = p.a1 + p.b1;
    const double tractorGroup = c.tractorRear * p.tractorRearGroupRadius * p.tractorRearGroupRadius;
    return positive(c.tractorFront) && positive(c.tractorRear)
               ? tractorWheelbase +
                     tractorGroup * (1.0 / c.tractorFront + 1.0 / c.tractorRear) / tractorWheelbase
               : std::numeric_limits<double>::quiet_NaN();
}

}  // namespace csi
