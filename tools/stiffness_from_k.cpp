// Measures the understeer gradient K1 = K * L1 (K is the stability factor of
// 1 / (1 + K U^2)) and the articulation gradient K2 from steady cornering logs,
// and turns them into C1f, C1r, C2r for the (K27) model. Not part of the build.
//
// Steady-state data fix only differences of the axle compliances
// D_i = W_i / (g C_i), docs/5 (S10)-(S12):
//   K1 = D1f - D1r,   K2 = D1r - D2r,
// with W_i the static axle loads including the kingpin load (S6). One level has
// to come from elsewhere. By default it is the front axle: same tyres and
// steering as the bare-tractor tuning, stiffness scaled with its load. With a
// lateral_velocity column the rear-axle sideslip is measured as well, which
// fixes the level from data.
//
//   g++ -std=c++17 -O2 -I include tools/stiffness_from_k.cpp src/*.cpp
//       -o build-tools/stiffness_from_k.exe
//   build-tools/stiffness_from_k.exe --help
#include "truck_model/articulated_vehicle.hpp"
#include "truck_model/steady_state_gradient.hpp"
#include "truck_model/stiffness_data.hpp"
#include "truck_model/stiffness_model.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

namespace tk = truck_model;
using cd = std::complex<double>;

constexpr double kG = tk::kStiffnessGravity;
constexpr double kDeg = 57.29577951308232;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

const char* const kUsage = R"(usage: stiffness_from_k [options] [run.csv ...]

Without logs: prints the K <-> C1r map for the configured vehicle and checks
the stiffness set in use. With logs: measures K1, K2 on quasi-steady stretches
and derives C1f, C1r, C2r.

CSV: header row, comma separated, one recording per file (time gaps > 0.5 s
split it). Columns in any order:
  time                  [s]
  steering              road-wheel angle the MPC uses, left positive [rad]
  yaw_rate              truck IMU, left positive [rad/s]
  speed                 [m/s]; rows below 0.05 m/s are standstill (gyro bias)
  lateral_acceleration  truck IMU specific force, left positive [m/s^2];
                        optional, U * yaw_rate is used without it (flat ground)
  articulation          phi = theta1 - theta2 [rad]; optional, only on rows
                        where a lidar scan arrived (or every row if fused)
  lateral_velocity      truck body-frame lateral velocity at --vy-lever ahead
                        of the truck CG [m/s]; optional (GNSS/INS)

Vehicle (defaults: the bare tractor as given, the trailer as assumed):
  --m1 --iz1 --a1 --b1          tractor mass, yaw inertia, CG to axles
  --d1 --m2 --iz2 --a2 --b2     CG to kingpin, trailer mass/inertia/geometry
  --axle-loads F R T            weighed static axle loads with the trailer [kg];
                                derive m2, d1, a2, b2 together with --L2
  --L2 x                        kingpin to trailer axle-group centre [m] (7.7)
  --solo                        bare tractor (m2 = 10, iz2 = 10)
  --tandem-spacing s            drive tandem axle spacing [m] (0 = single axle)
  --trailer-spacing s           trailer tri-axle spacing [m] (0 = single axle)
Level (the part K cannot fix):
  --c1f-solo x                  front stiffness of the bare-tractor tuning (2e5)
  --front-exponent e            C1f = c1f-solo * (W1f / W1f,solo)^e (1.0)
  --c1f x                       front stiffness given directly
  --current c1f c1r c2r         stiffness set in use, for comparison
Data:
  --deg                         steering, yaw_rate, articulation in deg, deg/s
  --steering-ratio n            steering column is the steering-wheel angle
  --yaw-bias b                  gyro bias (default: standstill mean)
  --vy-lever x                  lateral_velocity point ahead of the CG [m]
  --smooth t                    centred moving average before gating [s] (0.2)
  --min-speed v                 gate (8 m/s); lower it for slow test tracks
  --max-ay a                    linear-tyre limit [m/s^2] (2.2)
  --gate-rate r --gate-ay a --gate-speed v
                                steadiness spreads over 1.5 s (0.6 deg/s,
                                0.3 m/s^2, 0.5 m/s)
  --lidar-delay t               articulation latency [s] (0.25; 0 if fused)
  --no-accel-cal                keep the accelerometer as logged (banked roads)

Procedure: flat ground, constant speed, steady circles left and right at
lateral accelerations 0.5 / 1.0 / 1.5 m/s^2, each held >= 6 s, at two or more
speeds (e.g. 8 and 15 m/s), plus 30 s of standstill for the gyro bias.
)";

struct Options {
    double m1{9300.0};
    double iz1{40000.0};
    double a1{1.493};
    double b1{2.982};
    double d1{2.682};
    double m2{40000.0};
    double iz2{3.0e5};
    double a2{4.6};
    double b2{3.1};
    bool solo{false};
    bool haveAxleLoads{false};
    std::array<double, 3> axleLoads{};
    double trailerWheelbase{7.7};
    double tandemSpacing{0.0};
    double trailerSpacing{0.0};

    double soloFront{2.0e5};
    double frontExponent{1.0};
    double front{kNaN};
    std::array<double, 3> current{2.0e5, 1.0e5, 2.5e5};

    bool degrees{false};
    bool accelerometerCalibration{true};
    double steeringRatio{1.0};
    double yawBias{kNaN};
    double vyLever{0.0};
    double smooth{0.2};
    double minimumSpeed{8.0};
    double maximumLateralAcceleration{2.2};
    double gateRate{0.6};
    double gateAcceleration{0.3};
    double gateSpeed{0.5};
    double lidarDelay{0.25};
    std::vector<std::string> files;
};

bool parseOptions(int argc, char** argv, Options& o, std::string& error, bool& help) {
    int i = 1;
    const auto number = [&](double& out) {
        if (i + 1 >= argc) {
            error = std::string(argv[i]) + " needs a value";
            return false;
        }
        const char* text = argv[++i];
        char* end = nullptr;
        out = std::strtod(text, &end);
        if (end == text || *end != '\0' || !std::isfinite(out)) {
            error = std::string("not a number: ") + text;
            return false;
        }
        return true;
    };
    const std::map<std::string, double*> scalars{
        {"--m1", &o.m1}, {"--iz1", &o.iz1}, {"--a1", &o.a1}, {"--b1", &o.b1},
        {"--d1", &o.d1}, {"--m2", &o.m2}, {"--iz2", &o.iz2}, {"--a2", &o.a2},
        {"--b2", &o.b2}, {"--L2", &o.trailerWheelbase},
        {"--tandem-spacing", &o.tandemSpacing}, {"--trailer-spacing", &o.trailerSpacing},
        {"--c1f-solo", &o.soloFront}, {"--front-exponent", &o.frontExponent},
        {"--c1f", &o.front}, {"--steering-ratio", &o.steeringRatio},
        {"--yaw-bias", &o.yawBias}, {"--vy-lever", &o.vyLever}, {"--smooth", &o.smooth},
        {"--min-speed", &o.minimumSpeed}, {"--max-ay", &o.maximumLateralAcceleration},
        {"--gate-rate", &o.gateRate}, {"--gate-ay", &o.gateAcceleration},
        {"--gate-speed", &o.gateSpeed}, {"--lidar-delay", &o.lidarDelay}};
    for (; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            help = true;
            return true;
        }
        if (arg == "--deg") {
            o.degrees = true;
        } else if (arg == "--no-accel-cal") {
            o.accelerometerCalibration = false;
        } else if (arg == "--solo") {
            o.solo = true;
        } else if (arg == "--axle-loads" || arg == "--current") {
            auto& target = arg == "--axle-loads" ? o.axleLoads : o.current;
            for (double& value : target) {
                if (!number(value)) {
                    return false;
                }
            }
            o.haveAxleLoads = o.haveAxleLoads || arg == "--axle-loads";
        } else if (const auto it = scalars.find(arg); it != scalars.end()) {
            if (!number(*it->second)) {
                return false;
            }
        } else if (arg.rfind("--", 0) == 0) {
            error = "unknown option " + arg;
            return false;
        } else {
            o.files.push_back(arg);
        }
    }
    if (!(o.steeringRatio > 0.0) || !(o.smooth >= 0.0) || !(o.trailerWheelbase > 0.0)) {
        error = "--steering-ratio and --L2 must be > 0, --smooth >= 0";
        return false;
    }
    return true;
}

// ------------------------------------------------------------------ vehicle

tk::Parameters vehicleFrom(const Options& o) {
    tk::Parameters p;
    p.m1 = o.m1;
    p.iz1 = o.iz1;
    p.a1 = o.a1;
    p.b1 = o.b1;
    p.d1 = o.d1;
    p.m2 = o.m2;
    p.iz2 = o.iz2;
    p.a2 = o.a2;
    p.b2 = o.b2;
    p.vx = 15.0;
    if (o.solo) {
        p.m2 = 10.0;
        p.iz2 = 10.0;
    } else if (o.haveAxleLoads) {
        // Moments about the truck axles: the kingpin load P sits b1 - d1 ahead
        // of the rear axle, and the trailer axle group carries m2 - P.
        const double l1 = o.a1 + o.b1;
        const double kingpin = o.axleLoads[0] + o.axleLoads[1] - o.m1;
        if (!(kingpin > 0.0) || !(o.axleLoads[2] > 0.0)) {
            throw std::invalid_argument(
                "--axle-loads: truck axles must weigh more than --m1 and the trailer > 0");
        }
        p.d1 = o.b1 - (o.axleLoads[0] - o.m1 * o.b1 / l1) * l1 / kingpin;
        p.m2 = kingpin + o.axleLoads[2];
        p.b2 = kingpin * o.trailerWheelbase / p.m2;
        p.a2 = o.trailerWheelbase - p.b2;
    }
    p.tractorRearGroupRadius = 0.5 * o.tandemSpacing;
    p.semitrailerGroupRadius = o.trailerSpacing * std::sqrt(2.0 / 3.0);
    p.c1f = o.current[0];
    p.c1r = o.current[1];
    p.c2r = o.current[2];
    const auto error = p.validationError();
    if (!error.empty()) {
        throw std::invalid_argument("vehicle: " + error);
    }
    return p;
}

double frontAnchor(const Options& o, const tk::AxleLoads& loads) {
    if (std::isfinite(o.front)) {
        return o.front;
    }
    const double soloFrontLoad = o.m1 * kG * o.b1 / (o.a1 + o.b1);
    return o.soloFront * std::pow(loads.tractorFront / soloFrontLoad, o.frontExponent);
}

// Complex Hessenberg QR; the matrices here are 4x4.
std::vector<cd> eigenvalues(const tk::Matrix<4, 4>& m) {
    constexpr int n = 4;
    std::array<std::array<cd, n>, n> a{};
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            a[i][j] = m[i][j];
        }
    }
    for (int k = 0; k + 2 < n; ++k) {
        double norm = 0.0;
        for (int i = k + 1; i < n; ++i) {
            norm += std::norm(a[i][k]);
        }
        norm = std::sqrt(norm);
        if (norm < 1e-300) {
            continue;
        }
        const cd x0 = a[k + 1][k];
        const cd phase = std::abs(x0) > 0.0 ? x0 / std::abs(x0) : cd(1.0, 0.0);
        std::array<cd, n> v{};
        v[k + 1] = x0 + phase * norm;
        for (int i = k + 2; i < n; ++i) {
            v[i] = a[i][k];
        }
        double vv = 0.0;
        for (int i = k + 1; i < n; ++i) {
            vv += std::norm(v[i]);
        }
        for (int j = 0; j < n; ++j) {
            cd s = 0.0;
            for (int i = k + 1; i < n; ++i) {
                s += std::conj(v[i]) * a[i][j];
            }
            s *= 2.0 / vv;
            for (int i = k + 1; i < n; ++i) {
                a[i][j] -= v[i] * s;
            }
        }
        for (int i = 0; i < n; ++i) {
            cd s = 0.0;
            for (int j = k + 1; j < n; ++j) {
                s += a[i][j] * v[j];
            }
            s *= 2.0 / vv;
            for (int j = k + 1; j < n; ++j) {
                a[i][j] -= s * std::conj(v[j]);
            }
        }
    }
    std::vector<cd> result;
    int hi = n - 1;
    int iterations = 0;
    while (hi >= 0) {
        int l = hi;
        while (l > 0) {
            const double scale = std::abs(a[l - 1][l - 1]) + std::abs(a[l][l]);
            if (std::abs(a[l][l - 1]) < 1e-14 * (scale > 0.0 ? scale : 1.0)) {
                break;
            }
            --l;
        }
        if (l == hi || iterations > 5000) {
            result.push_back(a[hi][hi]);
            --hi;
            iterations = 0;
            continue;
        }
        const cd trace = a[hi - 1][hi - 1] + a[hi][hi];
        const cd det = a[hi - 1][hi - 1] * a[hi][hi] - a[hi - 1][hi] * a[hi][hi - 1];
        const cd disc = std::sqrt(trace * trace / 4.0 - det);
        const cd mu1 = trace / 2.0 + disc;
        const cd mu2 = trace / 2.0 - disc;
        cd mu = std::abs(mu1 - a[hi][hi]) < std::abs(mu2 - a[hi][hi]) ? mu1 : mu2;
        if (++iterations % 11 == 0) {
            mu += std::abs(a[hi][hi - 1]);
        }
        std::array<cd, n> cs{};
        std::array<cd, n> sn{};
        for (int i = l; i <= hi; ++i) {
            a[i][i] -= mu;
        }
        for (int k = l; k < hi; ++k) {
            const double r = std::sqrt(std::norm(a[k][k]) + std::norm(a[k + 1][k]));
            const cd c = r == 0.0 ? cd(1.0, 0.0) : a[k][k] / r;
            const cd s = r == 0.0 ? cd(0.0, 0.0) : a[k + 1][k] / r;
            for (int j = k; j <= hi; ++j) {
                const cd t1 = a[k][j];
                const cd t2 = a[k + 1][j];
                a[k][j] = std::conj(c) * t1 + std::conj(s) * t2;
                a[k + 1][j] = -s * t1 + c * t2;
            }
            cs[k] = c;
            sn[k] = s;
        }
        for (int k = l; k < hi; ++k) {
            for (int i = l; i <= std::min(k + 2, hi); ++i) {
                const cd t1 = a[i][k];
                const cd t2 = a[i][k + 1];
                a[i][k] = t1 * cs[k] + t2 * sn[k];
                a[i][k + 1] = -t1 * std::conj(sn[k]) + t2 * std::conj(cs[k]);
            }
        }
        for (int i = l; i <= hi; ++i) {
            a[i][i] += mu;
        }
    }
    return result;
}

std::string speedText(double speed) {
    if (!std::isfinite(speed)) {
        return "none";
    }
    char text[32];
    std::snprintf(text, sizeof text, "%.1f m/s", speed);
    return text;
}

void reportModel(const char* label, tk::Parameters p, bool trailer) {
    const auto c = tk::steadyStateCoordinates(p);
    const auto wheelbases = tk::equivalentWheelbases(p);
    const double l1 = p.a1 + p.b1;
    std::printf("  %s\n", label);
    std::printf("    C1f %.0f  C1r %.0f  C2r %.0f kN/rad | K1 %+.3f deg/(m/s^2)  K %+.5f s^2/m^2",
                p.c1f / 1e3, p.c1r / 1e3, p.c2r / 1e3, c.understeerGradient * kDeg,
                c.understeerGradient / l1);
    if (trailer) {
        std::printf("  K2 %+.3f deg/(m/s^2)", c.articulationGradient * kDeg);
    }
    std::printf(" | critical speed %s\n", speedText(tk::criticalSpeed(p)).c_str());
    std::printf("    1/(1+K U^2):");
    for (const double u : {10.0, 15.0, 20.0}) {
        std::printf("  %2.0f m/s %+.3f", u,
                    l1 / (wheelbases.tractor + c.understeerGradient * u * u));
    }
    std::printf("\n    open-loop poles (max real part; trailer/yaw pair):");
    for (const double u : {5.0, 10.0, 15.0, 20.0}) {
        p.vx = u;
        double maxReal = -std::numeric_limits<double>::infinity();
        cd pair{0.0, 0.0};
        for (const cd s : eigenvalues(tk::buildDynamicModel(p).a)) {
            maxReal = std::max(maxReal, s.real());
            if (s.imag() > 1e-6 && s.imag() > pair.imag()) {
                pair = s;
            }
        }
        std::printf("  %2.0f m/s: %+.2f", u, maxReal);
        if (pair.imag() > 0.0) {
            std::printf(" (%.2f Hz, zeta %.2f)", pair.imag() / (2.0 * 3.14159265358979323846),
                        -pair.real() / std::abs(pair));
        }
        if (maxReal > 0.0) {
            std::printf(" UNSTABLE");
        }
    }
    std::printf("\n");
}

void printKMap(tk::Parameters p, const tk::AxleLoads& loads, double c1f, bool trailer) {
    const double l1 = p.a1 + p.b1;
    const double d1f = loads.tractorFront / (kG * c1f);
    std::printf("\nK map with C1f = %.0f kN/rad (D1f = %.3f deg/(m/s^2))%s\n", c1f / 1e3,
                d1f * kDeg, trailer ? "; C2r assumes K2 = 0" : "");
    std::printf("  %-17s %-13s %-25s %-10s %-13s %s\n", "K1 [deg/(m/s^2)]", "K [s^2/m^2]",
                "1/(1+KU^2) 10/15/20 m/s", "critical", "C1r [kN/rad]", "C2r [kN/rad]");
    for (const double k1Deg : {-0.50, -0.25, 0.0, 0.25, 0.50}) {
        const double k1 = k1Deg / kDeg;
        const double d1r = d1f - k1;
        if (!(d1r > 0.0)) {
            continue;
        }
        p.c1f = c1f;
        p.c1r = loads.tractorRear / (kG * d1r);
        if (trailer) {
            p.c2r = loads.semitrailer / (kG * d1r);
        }
        const auto wheelbases = tk::equivalentWheelbases(p);
        const auto c = tk::steadyStateCoordinates(p);
        char gains[64];
        std::snprintf(gains, sizeof gains, "%.3f / %.3f / %.3f",
                      l1 / (wheelbases.tractor + c.understeerGradient * 100.0),
                      l1 / (wheelbases.tractor + c.understeerGradient * 225.0),
                      l1 / (wheelbases.tractor + c.understeerGradient * 400.0));
        char trailerColumn[32] = "-";
        if (trailer) {
            std::snprintf(trailerColumn, sizeof trailerColumn, "%.0f", p.c2r / 1e3);
        }
        std::printf("  %+-17.2f %+-13.5f %-25s %-10s %-13.0f %s\n", k1Deg, k1 / l1, gains,
                    speedText(tk::criticalSpeed(p)).c_str(), p.c1r / 1e3, trailerColumn);
    }
}

// ------------------------------------------------------------------ data

struct Row {
    double time{};
    double steering{};
    double yawRate{};
    double speed{};
    double lateralAcceleration{kNaN};
    double articulation{kNaN};
    double lateralVelocity{kNaN};
};

struct LogSet {
    std::vector<std::vector<Row>> segments;
    bool hasAccelerometer{true};
    bool hasArticulation{false};
    bool hasLateralVelocity{false};
    std::size_t rows{};
    std::vector<double> standstillRates;
};

std::string trimmed(std::string text) {
    const auto first = text.find_first_not_of(" \t\r\n\"");
    const auto last = text.find_last_not_of(" \t\r\n\"");
    if (first == std::string::npos) {
        return {};
    }
    text = text.substr(first, last - first + 1);
    std::transform(text.begin(), text.end(), text.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return text;
}

std::vector<std::string> split(const std::string& line) {
    std::vector<std::string> fields;
    std::stringstream stream(line);
    std::string field;
    while (std::getline(stream, field, ',')) {
        fields.push_back(trimmed(field));
    }
    if (!line.empty() && line.back() == ',') {
        fields.emplace_back();
    }
    return fields;
}

double parseField(const std::vector<std::string>& fields, int column) {
    if (column < 0 || column >= static_cast<int>(fields.size()) || fields[column].empty()) {
        return kNaN;
    }
    char* end = nullptr;
    const double value = std::strtod(fields[column].c_str(), &end);
    return end == fields[column].c_str() ? kNaN : value;
}

void readLog(const std::string& path, const Options& o, LogSet& logs) {
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot open " + path);
    }
    std::string line;
    if (!std::getline(file, line)) {
        throw std::runtime_error(path + " is empty");
    }
    const auto header = split(line);
    const auto column = [&header](const char* name) {
        const auto it = std::find(header.begin(), header.end(), name);
        return it == header.end() ? -1 : static_cast<int>(it - header.begin());
    };
    const int time = column("time");
    const int steering = column("steering");
    const int yawRate = column("yaw_rate");
    const int speed = column("speed");
    const int acceleration = column("lateral_acceleration");
    const int articulation = column("articulation");
    const int lateralVelocity = column("lateral_velocity");
    if (time < 0 || steering < 0 || yawRate < 0 || speed < 0) {
        throw std::runtime_error(path + ": need columns time, steering, yaw_rate, speed");
    }
    logs.hasAccelerometer = logs.hasAccelerometer && acceleration >= 0;
    logs.hasArticulation = logs.hasArticulation || articulation >= 0;
    logs.hasLateralVelocity = logs.hasLateralVelocity || lateralVelocity >= 0;
    const double angle = o.degrees ? 1.0 / kDeg : 1.0;

    std::vector<Row> segment;
    while (std::getline(file, line)) {
        if (trimmed(line).empty()) {
            continue;
        }
        const auto fields = split(line);
        Row row;
        row.time = parseField(fields, time);
        row.steering = parseField(fields, steering) * angle / o.steeringRatio;
        row.yawRate = parseField(fields, yawRate) * angle;
        row.speed = parseField(fields, speed);
        row.lateralAcceleration = parseField(fields, acceleration);
        row.articulation = parseField(fields, articulation) * angle;
        row.lateralVelocity = parseField(fields, lateralVelocity);
        if (!std::isfinite(row.time) || !std::isfinite(row.steering) ||
            !std::isfinite(row.yawRate) || !std::isfinite(row.speed)) {
            continue;
        }
        ++logs.rows;
        if (std::abs(row.speed) < 0.05) {
            logs.standstillRates.push_back(row.yawRate);
        }
        if (!segment.empty() &&
            (row.time <= segment.back().time || row.time - segment.back().time > 0.5)) {
            logs.segments.push_back(std::move(segment));
            segment.clear();
        }
        segment.push_back(row);
    }
    if (!segment.empty()) {
        logs.segments.push_back(std::move(segment));
    }
}

// Centred moving average of the vehicle channels; the gate and the fit only
// use quasi-steady stretches, where it changes nothing but the noise.
void smoothSegment(std::vector<Row>& rows, double width) {
    if (width <= 0.0 || rows.size() < 3) {
        return;
    }
    const auto original = rows;
    std::size_t lo = 0;
    std::size_t hi = 0;
    std::array<double, 4> sum{};
    std::size_t count = 0;
    const auto channels = [](const Row& r) {
        return std::array<double, 4>{
            r.steering, r.yawRate, r.speed,
            std::isfinite(r.lateralAcceleration) ? r.lateralAcceleration : 0.0};
    };
    for (std::size_t i = 0; i < rows.size(); ++i) {
        while (hi < original.size() && original[hi].time <= original[i].time + 0.5 * width) {
            const auto c = channels(original[hi++]);
            for (std::size_t k = 0; k < sum.size(); ++k) {
                sum[k] += c[k];
            }
            ++count;
        }
        while (original[lo].time < original[i].time - 0.5 * width) {
            const auto c = channels(original[lo++]);
            for (std::size_t k = 0; k < sum.size(); ++k) {
                sum[k] -= c[k];
            }
            --count;
        }
        rows[i].steering = sum[0] / count;
        rows[i].yawRate = sum[1] / count;
        rows[i].speed = sum[2] / count;
        if (std::isfinite(original[i].lateralAcceleration)) {
            rows[i].lateralAcceleration = sum[3] / count;
        }
    }
}

// ------------------------------------------------------------------ fitting

template <std::size_t N>
struct LeastSquares {
    std::array<std::array<double, N>, N> normal{};
    std::array<double, N> rhs{};
    double zz{};
    std::size_t count{};

    void add(const std::array<double, N>& phi, double z) {
        for (std::size_t i = 0; i < N; ++i) {
            for (std::size_t j = 0; j < N; ++j) {
                normal[i][j] += phi[i] * phi[j];
            }
            rhs[i] += phi[i] * z;
        }
        zz += z * z;
        ++count;
    }

    struct Solution {
        bool valid{};
        std::array<double, N> beta{};
        std::array<double, N> sigma{};
    };

    [[nodiscard]] Solution solve() const {
        Solution s;
        if (count <= N + 1) {
            return s;
        }
        std::array<std::array<double, 2 * N>, N> m{};
        for (std::size_t i = 0; i < N; ++i) {
            for (std::size_t j = 0; j < N; ++j) {
                m[i][j] = normal[i][j];
            }
            m[i][N + i] = 1.0;
        }
        for (std::size_t col = 0; col < N; ++col) {
            std::size_t pivot = col;
            for (std::size_t r = col + 1; r < N; ++r) {
                if (std::abs(m[r][col]) > std::abs(m[pivot][col])) {
                    pivot = r;
                }
            }
            if (std::abs(m[pivot][col]) < 1e-12 * (std::abs(normal[col][col]) + 1e-300)) {
                return s;
            }
            std::swap(m[pivot], m[col]);
            const double scale = m[col][col];
            for (double& value : m[col]) {
                value /= scale;
            }
            for (std::size_t r = 0; r < N; ++r) {
                if (r != col) {
                    const double factor = m[r][col];
                    for (std::size_t k = 0; k < 2 * N; ++k) {
                        m[r][k] -= factor * m[col][k];
                    }
                }
            }
        }
        double explained = 0.0;
        for (std::size_t i = 0; i < N; ++i) {
            for (std::size_t j = 0; j < N; ++j) {
                s.beta[i] += m[i][N + j] * rhs[j];
            }
            explained += s.beta[i] * rhs[i];
        }
        const double variance =
            std::max(zz - explained, 0.0) / static_cast<double>(count - N);
        for (std::size_t i = 0; i < N; ++i) {
            s.sigma[i] = std::sqrt(variance * m[i][N + i]);
        }
        s.valid = true;
        return s;
    }

    // Correlation of regressors 1 and 2 (column 0 is the constant).
    [[nodiscard]] double correlation12() const {
        static_assert(N >= 3);
        const double n = static_cast<double>(count);
        const double sxx = normal[1][1] - normal[0][1] * normal[0][1] / n;
        const double sqq = normal[2][2] - normal[0][2] * normal[0][2] / n;
        const double sxq = normal[1][2] - normal[0][1] * normal[0][2] / n;
        return sxq / std::sqrt(std::max(sxx * sqq, 1e-300));
    }
};

struct Analysis {
    tk::GradientEstimate gradient;
    // delta - L1 r/U = delta0 + K1 ay + dL r/U: separates a wheelbase / ratio
    // error dL from K1 once the records span several speeds.
    LeastSquares<3> steeringFree;
    std::map<long, LeastSquares<2>> perSpeed;
    std::map<long, double> perSpeedSum;
    // Same for phi - Larm r/U = phi0 + K2 ay (+ dLarm r/U).
    LeastSquares<3> articulationFree;
    std::map<long, LeastSquares<2>> articulationPerSpeed;
    std::map<long, double> articulationPerSpeedSum;
    // Rear-axle sideslip alpha1r = -(vy1 - b1 r)/U = alpha0 + D1r ay (+ e r/U).
    LeastSquares<2> rearSlip;
    LeastSquares<3> rearSlipFree;
    double minimumSpeed{std::numeric_limits<double>::infinity()};
    double maximumSpeed{0.0};
    std::size_t articulationRecords{};
};

constexpr double kSpeedBin = 2.5;

Analysis analyse(const tk::Parameters& vehicle, const LogSet& logs, const Options& o,
                 double yawBias, const tk::GradientRegressionConfig& config) {
    Analysis result;
    tk::SteadyStateGradientEstimator estimator(vehicle, config);
    const Row* current = nullptr;
    estimator.setObserver([&](const tk::RegressionRecord& record) {
        if (record.kind == tk::RegressionRecord::Kind::articulation && current != nullptr) {
            // Emitted once the samples cover the scan window; on a quasi-steady
            // stretch the newest sample has the scan's speed and yaw rate.
            ++result.articulationRecords;
            const double q = (current->yawRate - yawBias) / current->speed;
            const long bin = std::lround(current->speed / kSpeedBin);
            result.articulationFree.add({1.0, record.x, q}, record.z);
            result.articulationPerSpeed[bin].add({1.0, record.x}, record.z);
            result.articulationPerSpeedSum[bin] += current->speed;
            return;
        }
        if (record.kind != tk::RegressionRecord::Kind::steering || current == nullptr) {
            return;
        }
        const double rate = current->yawRate - yawBias;
        const double q = rate / current->speed;
        const long bin = std::lround(current->speed / kSpeedBin);
        result.steeringFree.add({1.0, record.x, q}, record.z);
        result.perSpeed[bin].add({1.0, record.x}, record.z);
        result.perSpeedSum[bin] += current->speed;
        result.minimumSpeed = std::min(result.minimumSpeed, current->speed);
        result.maximumSpeed = std::max(result.maximumSpeed, current->speed);
        if (std::isfinite(current->lateralVelocity)) {
            const double vy1 = current->lateralVelocity - o.vyLever * rate;
            const double slip = -(vy1 - vehicle.b1 * rate) / current->speed;
            result.rearSlip.add({1.0, record.x}, slip);
            result.rearSlipFree.add({1.0, record.x, q}, slip);
        }
    });
    for (const auto& rows : logs.segments) {
        estimator.beginSegment();
        double lastScan = -std::numeric_limits<double>::infinity();
        for (const auto& row : rows) {
            if (std::isfinite(row.articulation) && row.time - lastScan >= 0.09) {
                estimator.addLidar({row.time, row.articulation});
                lastScan = row.time;
            }
        }
        for (const auto& row : rows) {
            if (row.speed < 0.1) {
                continue;
            }
            tk::LateralSample sample;
            sample.time = row.time;
            sample.steering = row.steering;
            sample.tractorYawRate = row.yawRate;
            sample.speed = row.speed;
            sample.lateralAcceleration = std::isfinite(row.lateralAcceleration)
                                             ? row.lateralAcceleration
                                             : row.speed * (row.yawRate - yawBias);
            current = &row;
            estimator.addSample(sample);
        }
        current = nullptr;
    }
    result.gradient = estimator.estimate();
    return result;
}

void printFit(const char* name, const tk::LinearFit& fit, const char* offsetName) {
    if (!fit.valid) {
        std::printf("  %s: NOT VALID (%.0f records, %.0f left / %.0f right; need >= 20 and >= 5"
                    " per side with |ay| > 0.3 m/s^2)\n",
                    name, fit.weight, fit.leftWeight, fit.rightWeight);
        return;
    }
    std::printf("  %s %+.3f +- %.3f deg/(m/s^2) | %s %+.3f deg | %.0f records (%.0f left, %.0f"
                " right), residual %.3f deg\n",
                name, fit.gradient * kDeg, std::sqrt(fit.covariance[1][1]) * kDeg, offsetName,
                fit.offset * kDeg, fit.weight, fit.leftWeight, fit.rightWeight,
                fit.residualStd * kDeg);
}

struct Derived {
    bool valid{};
    std::string problem;
    double c1f{};
    double c1r{};
    double c2r{};
    double c1rStd{};
    double c2rStd{};
};

// D1f from the level, D1r = D1f - K1, D2r = D1r - K2.
Derived fromFront(const tk::AxleLoads& loads, double c1f, double k1, double k1Std,
                  bool haveK2, double k2, double k2Std) {
    Derived d;
    d.c1f = c1f;
    const double d1f = loads.tractorFront / (kG * c1f);
    const double d1r = d1f - k1;
    if (!(d1r > 0.0)) {
        d.problem = "K1 exceeds the front compliance; the front level is too stiff";
        return d;
    }
    d.c1r = loads.tractorRear / (kG * d1r);
    d.c1rStd = d.c1r * k1Std / d1r;
    const double d2r = haveK2 ? d1r - k2 : d1r;
    if (!(d2r > 0.0)) {
        d.problem = "K2 exceeds the rear compliance";
        return d;
    }
    d.c2r = loads.semitrailer / (kG * d2r);
    d.c2rStd = haveK2 ? d.c2r * std::hypot(k1Std, k2Std) / d2r : 0.0;
    d.valid = true;
    return d;
}

}  // namespace

int main(int argc, char** argv) {
    Options o;
    std::string error;
    bool help = false;
    if (!parseOptions(argc, argv, o, error, help)) {
        std::fprintf(stderr, "%s\n\n%s", error.c_str(), kUsage);
        return 2;
    }
    if (help) {
        std::fputs(kUsage, stdout);
        return 0;
    }
    try {
        tk::Parameters vehicle = vehicleFrom(o);
        const auto loads = tk::staticAxleLoads(vehicle);
        const double c1f = frontAnchor(o, loads);
        const double l1 = vehicle.a1 + vehicle.b1;

        std::printf("Vehicle (%s)\n", o.solo ? "bare tractor" : "tractor + semitrailer");
        std::printf("  m1 %.0f kg, a1 %.3f m, b1 %.3f m, L1 %.3f m", vehicle.m1, vehicle.a1,
                    vehicle.b1, l1);
        if (!o.solo) {
            std::printf(" | d1 %.3f m (kingpin %.3f m ahead of the rear axle), m2 %.0f kg,"
                        " a2 %.3f m, b2 %.3f m%s",
                        vehicle.d1, vehicle.b1 - vehicle.d1, vehicle.m2, vehicle.a2, vehicle.b2,
                        o.haveAxleLoads ? " (from --axle-loads)" : " (assumed)");
        }
        std::printf("\n  static axle loads: front %.0f kg, rear %.0f kg", loads.tractorFront / kG,
                    loads.tractorRear / kG);
        if (!o.solo) {
            std::printf(", trailer %.0f kg, kingpin %.0f kg", loads.semitrailer / kG,
                        vehicle.m2 * vehicle.b2 / (vehicle.a2 + vehicle.b2));
        }
        std::printf("\n  front level: C1f = %.0f kN/rad (%s)\n", c1f / 1e3,
                    std::isfinite(o.front) ? "--c1f" : "bare-tractor value scaled with front load");

        reportModel("Stiffness set in use (--current):", vehicle, !o.solo);
        printKMap(vehicle, loads, c1f, !o.solo);

        if (o.files.empty()) {
            std::printf("\nNo logs given; measure K1 with steady cornering runs (see --help).\n");
            return 0;
        }

        LogSet logs;
        for (const auto& path : o.files) {
            readLog(path, o, logs);
        }
        for (auto& rows : logs.segments) {
            smoothSegment(rows, o.smooth);
        }
        double yawBias = o.yawBias;
        if (std::isfinite(yawBias)) {
            yawBias *= o.degrees ? 1.0 / kDeg : 1.0;
        } else if (logs.standstillRates.size() >= 40) {
            double sum = 0.0;
            for (const double r : logs.standstillRates) {
                sum += r;
            }
            yawBias = sum / static_cast<double>(logs.standstillRates.size());
        } else {
            yawBias = 0.0;
        }
        std::printf("\nLogs: %zu files, %zu rows, %zu segments; gyro bias %+.3f deg/s (%s)\n",
                    o.files.size(), logs.rows, logs.segments.size(), yawBias * kDeg,
                    std::isfinite(o.yawBias) ? "--yaw-bias"
                    : logs.standstillRates.size() >= 40
                        ? "standstill mean"
                        : "no standstill data, assumed 0: K1 offset becomes speed dependent");

        tk::GradientRegressionConfig config;
        config.minimumSpeed = o.minimumSpeed;
        config.maximumLateralAcceleration = o.maximumLateralAcceleration;
        config.maximumYawRateSpread = o.gateRate / kDeg;
        config.maximumAccelerationSpread = o.gateAcceleration;
        config.maximumSpeedSpread = o.gateSpeed;
        config.lidarDelay = o.lidarDelay;
        config.yawRateBias = yawBias;

        Analysis analysis = analyse(vehicle, logs, o, yawBias, config);
        if (logs.hasAccelerometer && o.accelerometerCalibration &&
            analysis.gradient.accelerometer.valid) {
            // (B11): flat-ground calibration of roll contamination and bias.
            config.accelerometerScale = analysis.gradient.accelerometer.gradient;
            config.accelerometerBias = analysis.gradient.accelerometer.offset;
            std::printf("  accelerometer: a_meas = %+.3f + %.4f * U r (flat ground assumed;"
                        " corrected before the fit)\n",
                        config.accelerometerBias, config.accelerometerScale);
            analysis = analyse(vehicle, logs, o, yawBias, config);
        } else if (!logs.hasAccelerometer) {
            std::printf("  lateral acceleration taken as U * yaw_rate (flat ground)\n");
        }

        Derived derived;
        tk::Parameters updated = vehicle;
        const bool groups = vehicle.tractorRearGroupRadius > 0.0 || vehicle.semitrailerGroupRadius > 0.0;
        for (int iteration = 0; iteration < (groups ? 3 : 1); ++iteration) {
            if (iteration > 0) {
                // The equivalent wheelbases (S14) depend on the stiffness ratios.
                analysis = analyse(updated, logs, o, yawBias, config);
            }
            const auto& steering = analysis.gradient.steering;
            const auto& articulation = analysis.gradient.articulation;
            if (!steering.valid) {
                break;
            }
            derived = fromFront(loads, c1f, steering.gradient, std::sqrt(steering.covariance[1][1]),
                                !o.solo && articulation.valid, articulation.gradient,
                                std::sqrt(articulation.covariance[1][1]));
            if (!derived.valid) {
                break;
            }
            if (o.solo) {
                // A massless trailer carries no force; keep the set in use.
                derived.c2r = o.current[2];
                derived.c2rStd = 0.0;
            }
            updated = tk::withStiffness(vehicle, {derived.c1f, derived.c1r, derived.c2r});
        }

        std::printf("\nSteady-state gradients (quasi-steady records, %.1f-%.1f m/s)\n",
                    std::isfinite(analysis.minimumSpeed) ? analysis.minimumSpeed : 0.0,
                    analysis.maximumSpeed);
        printFit("K1 (understeer)", analysis.gradient.steering, "steering offset");
        const auto& steering = analysis.gradient.steering;
        if (steering.valid) {
            std::printf("    -> K = K1 / L1 = %+.5f s^2/m^2 +- %.5f\n", steering.gradient / l1,
                        std::sqrt(steering.covariance[1][1]) / l1);
        }
        if (!o.solo) {
            if (logs.hasArticulation) {
                printFit("K2 (articulation)", analysis.gradient.articulation, "articulation offset");
            } else {
                std::printf("  K2: no articulation column, C2r assumes K2 = 0\n");
            }
        }

        std::printf("  apparent K1 per speed (a wheelbase or steering-ratio error dL shows as"
                    " K1 + dL/U^2), and the C1r it implies with the front level:\n");
        for (const auto& [bin, fit] : analysis.perSpeed) {
            const auto s = fit.solve();
            if (!s.valid) {
                continue;
            }
            const auto atSpeed = fromFront(loads, c1f, s.beta[1], s.sigma[1], false, 0.0, 0.0);
            std::printf("    %5.1f m/s: %+.3f +- %.3f deg/(m/s^2) (%zu records)",
                        analysis.perSpeedSum[bin] / static_cast<double>(fit.count),
                        s.beta[1] * kDeg, s.sigma[1] * kDeg, fit.count);
            if (atSpeed.valid) {
                std::printf(" -> C1r %.0f kN/rad", atSpeed.c1r / 1e3);
            }
            std::printf("\n");
        }
        const auto free = analysis.steeringFree.solve();
        if (free.valid && std::abs(analysis.steeringFree.correlation12()) < 0.995) {
            std::printf("  joint fit over speeds: K1 %+.3f +- %.3f deg/(m/s^2), effective wheelbase"
                        " L1 %+.3f +- %.3f m (%.3f m)\n",
                        free.beta[1] * kDeg, free.sigma[1] * kDeg, free.beta[2], free.sigma[2],
                        l1 + free.beta[2]);
            if (std::abs(free.beta[2]) > 3.0 * free.sigma[2] && std::abs(free.beta[2]) > 0.05) {
                std::printf("    the wheelbase term is significant: a single-axle model matches K1"
                            " at one speed only. Check the steering ratio, or model the axle"
                            " groups (--tandem-spacing / --trailer-spacing, and the same radii in"
                            " the MPC model)\n");
            }
        } else {
            std::printf("  joint fit over speeds: not separable (records span too few speeds);"
                        " K1 above is the apparent value at these speeds\n");
        }
        if (!o.solo && analysis.articulationRecords > 0) {
            std::printf("  apparent K2 per speed:");
            for (const auto& [bin, fit] : analysis.articulationPerSpeed) {
                const auto s = fit.solve();
                if (s.valid) {
                    std::printf("  %.1f m/s %+.3f +- %.3f",
                                analysis.articulationPerSpeedSum[bin] /
                                    static_cast<double>(fit.count),
                                s.beta[1] * kDeg, s.sigma[1] * kDeg);
                }
            }
            const auto articulationFree = analysis.articulationFree.solve();
            if (articulationFree.valid &&
                std::abs(analysis.articulationFree.correlation12()) < 0.995) {
                std::printf(" | joint: K2 %+.3f +- %.3f, arm %+.3f +- %.3f m",
                            articulationFree.beta[1] * kDeg, articulationFree.sigma[1] * kDeg,
                            articulationFree.beta[2], articulationFree.sigma[2]);
            }
            std::printf("\n");
        }

        if (!steering.valid) {
            std::printf("\nNo valid K1: drive steady circles, both directions, several lateral"
                        " accelerations (see the procedure in --help).\n");
            return 1;
        }
        std::printf("\nStiffness from K1%s and the front level\n", logs.hasArticulation ? ", K2" : "");
        if (!derived.valid) {
            std::printf("  cannot derive: %s\n", derived.problem.c_str());
            return 1;
        }
        std::printf("  C1f %.0f kN/rad (level) | C1r %.0f +- %.0f kN/rad | C2r %.0f +- %.0f kN/rad%s\n",
                    derived.c1f / 1e3, derived.c1r / 1e3, derived.c1rStd / 1e3, derived.c2r / 1e3,
                    derived.c2rStd / 1e3, logs.hasArticulation || o.solo ? "" : " (K2 = 0 assumed)");
        std::printf("  (the level only moves all three D_i together: a 10%% error in C1f changes C1r"
                    " and C2r by about 10%% and leaves K1, K2 untouched)\n");
        reportModel("Derived set:", updated, !o.solo);

        if (logs.hasLateralVelocity) {
            const auto slip = analysis.rearSlip.solve();
            const auto slipFree = analysis.rearSlipFree.solve();
            const bool separable = slipFree.valid &&
                                   std::abs(analysis.rearSlipFree.correlation12()) < 0.995;
            const double d1r = separable ? slipFree.beta[1] : slip.beta[1];
            const double d1rStd = separable ? slipFree.sigma[1] : slip.sigma[1];
            if (slip.valid && d1r > 0.0) {
                std::printf("\nLevel from the measured rear-axle sideslip: D1r %.3f +- %.3f"
                            " deg/(m/s^2) (front level gives %.3f)\n",
                            d1r * kDeg, d1rStd * kDeg,
                            (loads.tractorFront / (kG * c1f) - steering.gradient) * kDeg);
                const double frontFromSlip = loads.tractorFront / (kG * (steering.gradient + d1r));
                const auto bySlip = fromFront(loads, frontFromSlip, steering.gradient,
                                              std::sqrt(steering.covariance[1][1]),
                                              !o.solo && analysis.gradient.articulation.valid,
                                              analysis.gradient.articulation.gradient,
                                              std::sqrt(analysis.gradient.articulation.covariance[1][1]));
                if (bySlip.valid) {
                    reportModel("Set with the measured level:",
                                tk::withStiffness(vehicle, {bySlip.c1f, bySlip.c1r,
                                                            o.solo ? o.current[2] : bySlip.c2r}),
                                !o.solo);
                }
            } else {
                std::printf("\nRear-axle sideslip fit not usable (%zu records)\n",
                            analysis.rearSlip.count);
            }
        }
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
