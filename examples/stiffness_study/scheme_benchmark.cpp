// Scheme benchmark (docs/5, appendix C): every candidate estimator of
// C1f, C1r, C2r runs on the same truth-simulated test-track campaigns and is
// scored by its stiffness errors, its 2 s open-loop prediction errors on
// held-out runs and its run time.
//
//   truck_stiffness_schemes [--out DIR] [--figures DIR] [--quick] [--linear]
//                           [--sensitivity] [--direct] [--ablation] [--online]
//                           [--threads N]
//
// --linear replaces the truth vehicle by its (K27)-consistent reduction, which
// separates the bias of an estimator from its sensitivity to model error.
// --direct runs only the direct-swarm variants against the high-accuracy
// pipeline; with --sensitivity it varies the lidar noise and the staircases.
// --ablation (development; results not reported in docs/5) toggles the
// optional criterion changes of the direct swarm, adds the prediction-optimal
// stiffness and reduced test matrices; with --sensitivity, robustness cases.
// --online compares the online identifier, the direct scheme run as a
// periodic batch with its result gates and the hybrid "PSO first" scheme
// across coupling changes (docs/5 section 9.10).
#include "campaign.hpp"
#include "online_switching.hpp"
#include "schemes.hpp"
#include "svg_plot.hpp"
#include "truth_vehicle.hpp"

#include "truck_model/deterministic_random.hpp"
#include "truck_model/particle_swarm.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

namespace fs = std::filesystem;
namespace tk = truck_model;
namespace sc = stiffness_study::schemes;

constexpr double kToDeg = 57.29577951308232;

struct Options {
    std::string outputDirectory{"runs/scheme_benchmark"};
    std::string figuresDirectory;
    bool quick{false};
    bool linear{false};
    bool sensitivity{false};  // horizon and delay sweep of MS and EKF instead
    bool direct{false};       // only the direct-swarm variants and the final scheme
    bool ablation{false};     // criterion ablation of the direct swarm (development)
    bool online{false};       // online identifier against the periodic direct batch
    unsigned threads{4};
};

Options parse(int argc, char** argv) {
    Options options;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--out" && i + 1 < argc) {
            options.outputDirectory = argv[++i];
        } else if (arg == "--figures" && i + 1 < argc) {
            options.figuresDirectory = argv[++i];
        } else if (arg == "--quick") {
            options.quick = true;
        } else if (arg == "--linear") {
            options.linear = true;
        } else if (arg == "--sensitivity") {
            options.sensitivity = true;
        } else if (arg == "--direct") {
            options.direct = true;
        } else if (arg == "--ablation") {
            options.ablation = true;
        } else if (arg == "--online") {
            options.online = true;
        } else if (arg == "--threads" && i + 1 < argc) {
            options.threads = static_cast<unsigned>(std::max(1, std::atoi(argv[++i])));
        } else {
            std::cerr << "usage: truck_stiffness_schemes [--out DIR] [--figures DIR] [--quick] [--linear]"
                         " [--sensitivity] [--direct] [--ablation] [--online] [--threads N]\n";
            std::exit(2);
        }
    }
    if (options.figuresDirectory.empty()) {
        options.figuresDirectory = options.outputDirectory + "/figures";
    }
    return options;
}

struct DatasetSpec {
    std::string name;
    double semitrailerMass;
    std::uint64_t sensorSeed;
    std::uint64_t profileSeed;
};

struct Row {
    std::string dataset;
    sc::SchemeResult result;
    double error[3]{};  // [%]
    double rms{};       // [%]
    double lateral{};   // 2 s lateral RMS [m]
    double articulation{};  // 2 s articulation RMS [deg]
    double truthLateral{};
    double truthArticulation{};
};

double percent(double estimate, double truth) {
    return 100.0 * (estimate / truth - 1.0);
}

std::string fixed(double value, int decimals) {
    std::ostringstream text;
    text << std::fixed << std::setprecision(decimals) << value;
    return text.str();
}

std::string signedFixed(double value, int decimals) {
    std::ostringstream text;
    text << std::showpos << std::fixed << std::setprecision(decimals) << value;
    return text.str();
}

double meanSpeed(const tk::IdentificationSegment& segment) {
    double sum = 0.0;
    for (const auto& s : segment.samples) {
        sum += s.speed;
    }
    return sum / static_cast<double>(segment.samples.size());
}

sc::Context contextFor(const tk::Parameters& vehicle,
                       const std::vector<tk::IdentificationSegment>& segments,
                       const stiffness_study::SensorConfig& sensors) {
    std::vector<double> speeds;
    std::vector<std::string> kinds;
    for (const auto& segment : segments) {
        speeds.push_back(meanSpeed(segment));
        kinds.push_back(segment.label);
    }
    return sc::makeContext(vehicle, segments, speeds, kinds, sensors,
                           stiffness_study::standstillGyroBias(sensors));
}

// The criterion (S31) of section 6.5 and the experimental changes of section 7.4.
tk::DirectCalibrationConfig variant(tk::DirectCalibrationConfig config, bool offsets,
                                    bool levels, bool huber) {
    config.fitOutputOffsets = offsets;
    config.estimateNoiseLevels = levels;
    config.lidarHuberThreshold = huber ? 3.0 : 0.0;
    return config;
}

// The (K27) stiffness that predicts the held-out runs best: the 2 s lateral,
// yaw-rate and articulation RMS, each relative to its value with the truth
// stiffness, squared and summed, minimized by the swarm over ln C. A lower
// bound for any estimate from data.
sc::SchemeResult predictionOracle(const sc::Context& context,
                                  const std::vector<stiffness_study::SimulatedRun>& runs,
                                  const tk::CorneringStiffness& truth) {
    const auto clock = std::chrono::steady_clock::now();
    const auto reference = stiffness_study::predictionErrors(
        runs, tk::withStiffness(context.vehicle, truth), 2.0, 0.5);
    const double scale[3] = {reference.lateral.back(), reference.yawRate.back(),
                             reference.articulation.back()};
    const double c0[3] = {truth.tractorFront, truth.tractorRear, truth.semitrailer};
    std::vector<double> lower(3);
    std::vector<double> upper(3);
    for (std::size_t i = 0; i < 3; ++i) {
        lower[i] = std::log(0.6 * c0[i]);
        upper[i] = std::log(1.4 * c0[i]);
    }
    std::size_t evaluations = 0;
    const auto cost = [&](const std::vector<double>& t) {
        ++evaluations;
        const tk::CorneringStiffness c{std::exp(t[0]), std::exp(t[1]), std::exp(t[2])};
        const auto e = stiffness_study::predictionErrors(
            runs, tk::withStiffness(context.vehicle, c), 2.0, 0.5);
        const double a = e.lateral.back() / scale[0];
        const double b = e.yawRate.back() / scale[1];
        const double d = e.articulation.back() / scale[2];
        const double sum = a * a + b * b + d * d;
        return std::isfinite(sum) ? sum : std::numeric_limits<double>::infinity();
    };
    tk::SwarmOptions options;
    options.particles = 24;
    options.iterations = 60;
    options.stallIterations = 15;
    const auto swarm = tk::particleSwarm(cost, lower, upper, options);
    const tk::CorneringStiffness best{std::exp(swarm.best[0]), std::exp(swarm.best[1]),
                                      std::exp(swarm.best[2])};
    auto result = sc::finish(context, "ORACLE",
                             "prediction-optimal (K27) stiffness on the held-out runs",
                             tk::coordinatesFromStiffness(context.loads, best));
    result.evaluations = evaluations;
    result.seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - clock).count();
    return result;
}

tk::IdentificationSegment truncated(const tk::IdentificationSegment& segment, double duration) {
    tk::IdentificationSegment out;
    out.label = segment.label;
    const double end = segment.samples.front().time + duration;
    for (const auto& s : segment.samples) {
        if (s.time <= end) {
            out.samples.push_back(s);
        }
    }
    for (const auto& p : segment.lidar) {
        if (p.arrivalTime <= end) {
            out.lidar.push_back(p);
        }
    }
    return out;
}

// Reduced test matrices of the ablation, each a filter on the 12 segments.
struct ReducedMatrix {
    std::string id;
    std::string name;
    std::function<bool(const std::string& kind, double speed)> keep;
    double pseudoRandomDuration;  // truncation of the pseudo-random steers, 0: none [s]
};

std::vector<ReducedMatrix> reducedMatrices() {
    const auto near = [](double speed, double target) { return std::abs(speed - target) < 1.0; };
    return {
        {"M-noStair", "without the quasi-steady staircases",
         [](const std::string& k, double) { return k != "quasi-steady staircase"; }, 0.0},
        {"M-noSine", "without the sine steers",
         [](const std::string& k, double) { return k != "sine steer"; }, 0.0},
        {"M-noPRBS", "without the pseudo-random steers",
         [](const std::string& k, double) { return k != "pseudo-random steer"; }, 0.0},
        {"M-PRBS45", "pseudo-random steers cut to 45 s",
         [](const std::string&, double) { return true; }, 47.0},
        {"M-noStraight", "without the straight runs",
         [](const std::string& k, double) { return k != "straight"; }, 0.0},
        {"M-15", "15 m/s only",
         [near](const std::string&, double u) { return near(u, 15.0); }, 0.0},
        {"M-10+20", "10 and 20 m/s only",
         [near](const std::string&, double u) { return near(u, 10.0) || near(u, 20.0); }, 0.0},
        {"M-lean", "without the straight runs, pseudo-random steers cut to 45 s",
         [](const std::string& k, double) { return k != "straight"; }, 47.0},
    };
}

std::vector<Row> runDataset(const DatasetSpec& spec, bool quick, bool linear, bool directOnly,
                            bool ablation, std::mutex& logMutex) {
    auto vehicle = stiffness_study::studyGeometry(spec.semitrailerMass);
    if (linear) {
        vehicle.semitrailerGroupRadius = 0.0;
    }
    const stiffness_study::TruthVehicle truth(linear ? stiffness_study::linearTruthVehicle(vehicle)
                                                     : stiffness_study::defaultTruthVehicle(vehicle));
    const auto truthStiffness = truth.linearizedStiffness();
    stiffness_study::SensorConfig sensors;
    sensors.samplePeriod = 0.02;
    sensors.seed = spec.sensorSeed;
    const auto data = stiffness_study::testTrackCampaign(truth, sensors, {10.0, 15.0, 20.0},
                                                         quick, spec.profileSeed);
    std::vector<double> speeds;
    std::vector<std::string> kinds;
    for (const auto& segment : data.segments) {
        double sum = 0.0;
        for (const auto& s : segment.samples) {
            sum += s.speed;
        }
        speeds.push_back(sum / static_cast<double>(segment.samples.size()));
        kinds.push_back(segment.label);
    }
    auto context = sc::makeContext(vehicle, data.segments, speeds, kinds, sensors,
                                   stiffness_study::standstillGyroBias(sensors));
    auto validationSensors = sensors;
    validationSensors.seed = 5000;
    const auto validation = stiffness_study::validationCampaign(truth, validationSensors, quick);

    const auto log = [&](const sc::SchemeResult& r) {
        std::lock_guard<std::mutex> lock(logMutex);
        std::cout << "  [" << spec.name << "] " << std::setw(10) << std::left << r.id
                  << std::right;
        if (r.valid) {
            std::cout << " C1f " << signedFixed(percent(r.stiffness.tractorFront,
                                                        truthStiffness.tractorFront), 2)
                      << " %  C1r "
                      << signedFixed(percent(r.stiffness.tractorRear, truthStiffness.tractorRear),
                                     2)
                      << " %  C2r "
                      << signedFixed(percent(r.stiffness.semitrailer, truthStiffness.semitrailer),
                                     2)
                      << " %";
        } else {
            std::cout << " invalid";
        }
        std::cout << "  " << fixed(r.seconds, 1) << " s  " << r.note << '\n';
    };

    std::vector<sc::SchemeResult> results;
    const auto keep = [&](sc::SchemeResult r) {
        log(r);
        results.push_back(std::move(r));
    };
    auto direct = sc::directConfig(context);
    if (quick) {
        direct.swarm.iterations = 60;
    }
    if (directOnly && !ablation) {
        keep(sc::directSwarmScheme(context, direct, "DIRECT", "direct PSO on output error"));
        auto noAccelerometer = direct;
        noAccelerometer.useAccelerometer = false;
        keep(sc::directSwarmScheme(context, noAccelerometer, "DIRECT-ra",
                                   "direct PSO, yaw rate and lidar only"));
        auto searchedDelay = direct;
        searchedDelay.estimateLidarDelay = true;
        keep(sc::directSwarmScheme(context, searchedDelay, "DIRECT-ed",
                                   "direct PSO, mean lidar delay searched as a fourth element"));
        auto standstill = direct;
        standstill.estimateYawRateBias = false;
        standstill.yawRateBias = context.gyroBias;
        keep(sc::directSwarmScheme(context, standstill, "DIRECT-sb",
                                   "direct PSO, standstill gyro bias"));
        keep(sc::predictionErrorScheme(context, false, true));
    } else if (ablation) {
        auto unrefined = variant(direct, false, false, false);
        unrefined.refinementIterations = 0;
        keep(sc::directSwarmScheme(context, unrefined, "D-S31-np",
                                   "direct PSO, criterion (S31), no refinement"));
        keep(sc::directSwarmScheme(context, variant(direct, false, false, false), "D-S31",
                                   "direct PSO, criterion (S31)"));
        keep(sc::directSwarmScheme(context, variant(direct, true, false, false), "D-O",
                                   "(S31) + offsets fitted over all data"));
        keep(sc::directSwarmScheme(context, variant(direct, false, true, false), "D-N",
                                   "(S31) + estimated noise levels"));
        keep(sc::directSwarmScheme(context, variant(direct, false, false, true), "D-H",
                                   "(S31) + Huber lidar loss"));
        const auto all = variant(direct, true, true, true);
        keep(sc::directSwarmScheme(context, all, "D-ONH", "all three changes"));
        auto fast = all;
        fast.swarm.particles = 24;
        fast.swarm.iterations = quick ? 40 : 60;
        fast.swarm.stallIterations = 15;
        keep(sc::directSwarmScheme(context, fast, "D-ONH-24x60",
                                   "all three changes, 24 particles x 60 iterations"));
        keep(sc::predictionErrorScheme(context, false, true));
        keep(predictionOracle(context, validation.runs, truthStiffness));
        for (const auto& reduced : reducedMatrices()) {
            std::vector<tk::IdentificationSegment> segments;
            for (const auto& segment : data.segments) {
                if (!reduced.keep(segment.label, meanSpeed(segment))) {
                    continue;
                }
                segments.push_back(reduced.pseudoRandomDuration > 0.0 &&
                                           segment.label == "pseudo-random steer"
                                       ? truncated(segment, reduced.pseudoRandomDuration)
                                       : segment);
            }
            const auto subset = contextFor(vehicle, segments, sensors);
            keep(sc::directSwarmScheme(subset, all, reduced.id, reduced.name));
        }
    } else {
        keep(sc::priorScheme(context));
        keep(sc::regressionScheme(context));
        keep(sc::inverseDynamicsScheme(context));
        keep(sc::frequencyScheme(context, 1.5));
        keep(sc::frequencyScheme(context, 0.8));
        for (auto& r : sc::outputErrorSchemes(context, quick ? 20 : 60)) {
            keep(std::move(r));
        }
        tk::CalibrationResult map;
        keep(sc::predictionErrorScheme(context, false, false, &map));
        // Schemes that cannot estimate the lidar delay take the PEM estimate.
        context.nominalDelay = map.lidarDelay;
        keep(sc::predictionErrorScheme(context, true, false));
        keep(sc::multiStepScheme(context, 2.0));
        keep(sc::predictionErrorScheme(context, false, true));
        keep(sc::augmentedEkfScheme(context));
        keep(sc::particleScheme(context, quick ? 48 : 128));
        keep(sc::alternatingScheme(context, quick ? 6 : 15));
        keep(sc::mcmcScheme(context, map, quick ? 300 : 1500));
        keep(sc::directSwarmScheme(context, direct, "DIRECT", "direct PSO on output error"));
    }

    const auto truthPrediction =
        stiffness_study::predictionErrors(validation.runs, tk::withStiffness(vehicle, truthStiffness),
                                          2.0, 0.5);
    std::vector<Row> rows;
    for (const auto& r : results) {
        Row row;
        row.dataset = spec.name;
        row.result = r;
        row.truthLateral = truthPrediction.lateral.back();
        row.truthArticulation = truthPrediction.articulation.back() * kToDeg;
        if (r.valid) {
            row.error[0] = percent(r.stiffness.tractorFront, truthStiffness.tractorFront);
            row.error[1] = percent(r.stiffness.tractorRear, truthStiffness.tractorRear);
            row.error[2] = percent(r.stiffness.semitrailer, truthStiffness.semitrailer);
            row.rms = std::sqrt((row.error[0] * row.error[0] + row.error[1] * row.error[1] +
                                 row.error[2] * row.error[2]) /
                                3.0);
            const auto prediction = stiffness_study::predictionErrors(
                validation.runs, tk::withStiffness(vehicle, r.stiffness), 2.0, 0.5);
            row.lateral = prediction.lateral.back();
            row.articulation = prediction.articulation.back() * kToDeg;
        }
        rows.push_back(row);
    }
    return rows;
}

struct Aggregate {
    std::string id;
    std::string name;
    double absolute[3]{};
    double rms{};
    double worst{};
    double lateral{};
    double articulation{};
    double seconds{};
    std::size_t count{};
    std::size_t invalid{};
};

}  // namespace

// Horizon and delay sweep of the multi-step criterion and the augmented EKF on
// one nominal campaign, and the three leading schemes with a 3.5 deg lidar.
void runSensitivity(const Options& options) {
    std::ostringstream md;
    md << "# Sensitivity of the leading schemes (18 t #1, full truth)\n\n";
    md << "| case | scheme | C1f / C1r / C2r error [%] | RMS [%] | lateral 2 s [m] | phi 2 s [deg] |"
          " time [s] |\n|---|---|---|---|---|---|---|\n";
    for (const double lidarDeg : {0.5, 3.5}) {
        const auto vehicle = stiffness_study::studyGeometry(18000.0);
        const stiffness_study::TruthVehicle truth(stiffness_study::defaultTruthVehicle(vehicle));
        const auto truthStiffness = truth.linearizedStiffness();
        stiffness_study::SensorConfig sensors;
        sensors.samplePeriod = 0.02;
        sensors.seed = 1;
        sensors.lidarNoiseStd = lidarDeg * 0.017453292519943295;
        const auto data = stiffness_study::testTrackCampaign(truth, sensors, {10.0, 15.0, 20.0},
                                                             options.quick, 31);
        std::vector<double> speeds;
        std::vector<std::string> kinds;
        for (const auto& segment : data.segments) {
            double sum = 0.0;
            for (const auto& s : segment.samples) {
                sum += s.speed;
            }
            speeds.push_back(sum / static_cast<double>(segment.samples.size()));
            kinds.push_back(segment.label);
        }
        auto context = sc::makeContext(vehicle, data.segments, speeds, kinds, sensors,
                                       stiffness_study::standstillGyroBias(sensors));
        auto validationSensors = sensors;
        validationSensors.seed = 5000;
        const auto validation =
            stiffness_study::validationCampaign(truth, validationSensors, options.quick);
        const auto row = [&](const std::string& label, const sc::SchemeResult& r) {
            md << "| " << label << " | " << r.id << " | ";
            if (!r.valid) {
                md << "invalid | | | | " << fixed(r.seconds, 1) << " |\n";
                return;
            }
            const double e[3] = {percent(r.stiffness.tractorFront, truthStiffness.tractorFront),
                                 percent(r.stiffness.tractorRear, truthStiffness.tractorRear),
                                 percent(r.stiffness.semitrailer, truthStiffness.semitrailer)};
            const auto prediction = stiffness_study::predictionErrors(
                validation.runs, tk::withStiffness(vehicle, r.stiffness), 2.0, 0.5);
            md << signedFixed(e[0], 2) << " / " << signedFixed(e[1], 2) << " / "
               << signedFixed(e[2], 2) << " | "
               << fixed(std::sqrt((e[0] * e[0] + e[1] * e[1] + e[2] * e[2]) / 3.0), 2) << " | "
               << fixed(prediction.lateral.back(), 3) << " | "
               << fixed(prediction.articulation.back() * kToDeg, 3) << " | "
               << fixed(r.seconds, 1) << " |\n";
            std::cout << "  " << label << " " << r.id << " done\n";
        };
        const std::string lidar = "lidar " + fixed(lidarDeg, 1) + " deg";
        tk::CalibrationResult map;
        row(lidar, sc::predictionErrorScheme(context, false, false, &map));
        const double tau = map.lidarDelay;
        context.nominalDelay = tau;
        if (lidarDeg < 1.0) {
            for (const double horizon : {0.5, 1.0, 2.0, 3.0, 4.0}) {
                row(lidar + ", horizon " + fixed(horizon, 1) + " s",
                    sc::multiStepScheme(context, horizon));
            }
            for (const double shift : {-0.05, 0.05}) {
                auto shifted = context;
                shifted.nominalDelay = tau + shift;
                row(lidar + ", delay " + signedFixed(1000.0 * shift, 0) + " ms",
                    sc::multiStepScheme(shifted, 2.0));
                row(lidar + ", delay " + signedFixed(1000.0 * shift, 0) + " ms",
                    sc::augmentedEkfScheme(shifted));
            }
        }
        row(lidar + ", horizon 2.0 s", sc::multiStepScheme(context, 2.0));
        row(lidar, sc::augmentedEkfScheme(context));
    }
    std::ofstream(options.outputDirectory + "/sensitivity.md") << md.str();
    std::cout << '\n' << md.str();
}

// Direct PSO against the high-accuracy pipeline on one nominal campaign
// (docs/5 section 8.5): lidar noise and a reduced test matrix without the
// quasi-steady staircases.
void runDirectSensitivity(const Options& options) {
    std::ostringstream md;
    md << "# Direct PSO sensitivity (18 t #1, full truth)\n\n";
    md << "| case | scheme | C1f / C1r / C2r error [%] | RMS [%] | lateral 2 s [m] | phi 2 s [deg] |"
          " time [s] |\n|---|---|---|---|---|---|---|\n";
    const auto vehicle = stiffness_study::studyGeometry(18000.0);
    const stiffness_study::TruthVehicle truth(stiffness_study::defaultTruthVehicle(vehicle));
    const auto truthStiffness = truth.linearizedStiffness();
    for (const double lidarDeg : {0.5, 3.5}) {
        stiffness_study::SensorConfig sensors;
        sensors.samplePeriod = 0.02;
        sensors.seed = 1;
        sensors.lidarNoiseStd = lidarDeg * 0.017453292519943295;
        const auto data = stiffness_study::testTrackCampaign(truth, sensors, {10.0, 15.0, 20.0},
                                                             options.quick, 31);
        auto validationSensors = sensors;
        validationSensors.seed = 5000;
        const auto validation =
            stiffness_study::validationCampaign(truth, validationSensors, options.quick);
        for (const bool reduced : {false, true}) {
            std::vector<tk::IdentificationSegment> segments;
            for (const auto& segment : data.segments) {
                if (!(reduced && segment.label == "quasi-steady staircase")) {
                    segments.push_back(segment);
                }
            }
            const auto context = contextFor(vehicle, segments, sensors);
            const std::string label = "lidar " + fixed(lidarDeg, 1) + " deg, " +
                                      (reduced ? "no staircases" : "full matrix");
            std::vector<std::pair<std::string, sc::SchemeResult>> results{
                {label, sc::directSwarmScheme(context, sc::directConfig(context), "DIRECT",
                                              "direct PSO on output error")},
                {label, sc::predictionErrorScheme(context, false, true)}};
            // The known delay set wrong (true mean 0.25 s): not compensated at
            // all, and 0.1 s off either way.
            if (lidarDeg < 1.0 && !reduced) {
                for (const double delay : {0.0, 0.15, 0.35}) {
                    auto wrong = sc::directConfig(context);
                    wrong.lidarDelay = delay;
                    results.emplace_back(
                        "lidar 0.5 deg, full matrix, delay set to " + fixed(delay, 2) + " s",
                        sc::directSwarmScheme(context, wrong, "DIRECT", "direct PSO, delay set wrong"));
                }
            }
            for (const auto& [caseLabel, r] : results) {
                md << "| " << caseLabel << " | " << r.id << " | ";
                if (!r.valid) {
                    md << "invalid | | | | " << fixed(r.seconds, 1) << " |\n";
                    continue;
                }
                const double e[3] = {
                    percent(r.stiffness.tractorFront, truthStiffness.tractorFront),
                    percent(r.stiffness.tractorRear, truthStiffness.tractorRear),
                    percent(r.stiffness.semitrailer, truthStiffness.semitrailer)};
                const auto prediction = stiffness_study::predictionErrors(
                    validation.runs, tk::withStiffness(vehicle, r.stiffness), 2.0, 0.5);
                md << signedFixed(e[0], 2) << " / " << signedFixed(e[1], 2) << " / "
                   << signedFixed(e[2], 2) << " | "
                   << fixed(std::sqrt((e[0] * e[0] + e[1] * e[1] + e[2] * e[2]) / 3.0), 2)
                   << " | " << fixed(prediction.lateral.back(), 3) << " | "
                   << fixed(prediction.articulation.back() * kToDeg, 3) << " | "
                   << fixed(r.seconds, 1) << " |\n";
                std::cout << "  " << caseLabel << " " << r.id << " done\n";
            }
        }
    }
    std::ofstream(options.outputDirectory + "/direct_sensitivity.md") << md.str();
    std::cout << '\n' << md.str();
}

// Development (--ablation --sensitivity): robustness of the optional
// criterion changes of the direct PSO on one nominal campaign: lidar noise,
// gross lidar errors, misstated noise levels and a test matrix without the
// quasi-steady staircases; the pipeline where it applies.
struct RobustnessCase {
    std::string label;
    double lidarDeg;
    double grossErrorShare;   // lidar packets with an error of 5-15 deg
    double statedImuNoise;    // stated / true yaw-rate and accelerometer std
    double statedLidarNoise;  // stated / true lidar std
    bool withoutStaircases;
    bool pipeline;
};

void runAblationRobustness(const Options& options) {
    const std::vector<RobustnessCase> cases{
        {"lidar 0.5 deg", 0.5, 0.0, 1.0, 1.0, false, true},
        {"lidar 3.5 deg", 3.5, 0.0, 1.0, 1.0, false, true},
        {"lidar 0.5 deg, 2 % gross errors", 0.5, 0.02, 1.0, 1.0, false, true},
        {"lidar 3.5 deg, 2 % gross errors", 3.5, 0.02, 1.0, 1.0, false, false},
        {"IMU noise stated 3x", 0.5, 0.0, 3.0, 1.0, false, false},
        {"lidar noise stated 3x", 0.5, 0.0, 1.0, 3.0, false, false},
        {"lidar noise stated 1/3", 0.5, 0.0, 1.0, 1.0 / 3.0, false, false},
        {"lidar 0.5 deg, no staircases", 0.5, 0.0, 1.0, 1.0, true, true},
        {"lidar 3.5 deg, no staircases", 3.5, 0.0, 1.0, 1.0, true, true},
    };
    const auto vehicle = stiffness_study::studyGeometry(18000.0);
    const stiffness_study::TruthVehicle truth(stiffness_study::defaultTruthVehicle(vehicle));
    const auto truthStiffness = truth.linearizedStiffness();
    std::vector<std::string> lines(cases.size());
    std::mutex logMutex;
    std::size_t next = 0;
    std::mutex queueMutex;
    const auto worker = [&] {
        for (;;) {
            std::size_t index = 0;
            {
                std::lock_guard<std::mutex> lock(queueMutex);
                if (next >= cases.size()) {
                    return;
                }
                index = next++;
            }
            const auto& c = cases[index];
            stiffness_study::SensorConfig sensors;
            sensors.samplePeriod = 0.02;
            sensors.seed = 1;
            sensors.lidarNoiseStd = c.lidarDeg * 0.017453292519943295;
            auto data = stiffness_study::testTrackCampaign(truth, sensors, {10.0, 15.0, 20.0},
                                                           options.quick, 31);
            if (c.grossErrorShare > 0.0) {
                tk::DeterministicRandom random(999);
                for (auto& segment : data.segments) {
                    for (auto& packet : segment.lidar) {
                        if (random.uniform() < c.grossErrorShare) {
                            const double size = random.uniform(5.0, 15.0) * 0.017453292519943295;
                            packet.articulation += random.uniform() < 0.5 ? -size : size;
                        }
                    }
                }
            }
            std::vector<tk::IdentificationSegment> segments;
            for (const auto& segment : data.segments) {
                if (!(c.withoutStaircases && segment.label == "quasi-steady staircase")) {
                    segments.push_back(segment);
                }
            }
            const auto context = contextFor(vehicle, segments, sensors);
            auto validationSensors = sensors;
            validationSensors.seed = 5000;
            const auto validation =
                stiffness_study::validationCampaign(truth, validationSensors, options.quick);
            auto stated = sc::directConfig(context);
            stated.yawRateNoiseStd *= c.statedImuNoise;
            stated.accelerationNoiseStd *= c.statedImuNoise;
            stated.lidarNoiseStd *= c.statedLidarNoise;
            std::vector<sc::SchemeResult> results{
                sc::directSwarmScheme(context, variant(stated, false, false, false), "D-S31",
                                      "criterion (S31)"),
                sc::directSwarmScheme(context, variant(stated, true, false, false), "D-O",
                                      "+ fitted offsets"),
                sc::directSwarmScheme(context, variant(stated, false, true, false), "D-N",
                                      "+ noise levels"),
                sc::directSwarmScheme(context, variant(stated, false, false, true), "D-H",
                                      "+ Huber"),
                sc::directSwarmScheme(context, variant(stated, true, true, true), "D-ONH",
                                      "all three")};
            if (c.pipeline) {
                results.push_back(sc::predictionErrorScheme(context, false, true));
            }
            std::ostringstream md;
            for (const auto& r : results) {
                md << "| " << c.label << " | " << r.id << " | ";
                if (!r.valid) {
                    md << "invalid | | | | " << fixed(r.seconds, 1) << " |\n";
                    continue;
                }
                const double e[3] = {
                    percent(r.stiffness.tractorFront, truthStiffness.tractorFront),
                    percent(r.stiffness.tractorRear, truthStiffness.tractorRear),
                    percent(r.stiffness.semitrailer, truthStiffness.semitrailer)};
                const auto prediction = stiffness_study::predictionErrors(
                    validation.runs, tk::withStiffness(vehicle, r.stiffness), 2.0, 0.5);
                md << signedFixed(e[0], 2) << " / " << signedFixed(e[1], 2) << " / "
                   << signedFixed(e[2], 2) << " | "
                   << fixed(std::sqrt((e[0] * e[0] + e[1] * e[1] + e[2] * e[2]) / 3.0), 2)
                   << " | " << fixed(prediction.lateral.back(), 3) << " | "
                   << fixed(prediction.articulation.back() * kToDeg, 3) << " | "
                   << fixed(r.seconds, 1) << " |\n";
            }
            lines[index] = md.str();
            std::lock_guard<std::mutex> lock(logMutex);
            std::cout << "  " << c.label << " done\n";
        }
    };
    std::vector<std::thread> pool;
    for (unsigned t = 0; t < std::min<unsigned>(options.threads,
                                                static_cast<unsigned>(cases.size()));
         ++t) {
        pool.emplace_back(worker);
    }
    for (auto& thread : pool) {
        thread.join();
    }
    std::ostringstream md;
    md << "# Direct PSO robustness of the optional criterion changes (18 t #1, full truth)\n\n";
    md << "| case | scheme | C1f / C1r / C2r error [%] | RMS [%] | lateral 2 s [m] | phi 2 s [deg] |"
          " time [s] |\n|---|---|---|---|---|---|---|\n";
    for (const auto& line : lines) {
        md << line;
    }
    std::ofstream(options.outputDirectory + "/ablation_robustness.md") << md.str();
    std::cout << '\n' << md.str();
}

// --online (docs/5, section 9.10): the online identifier, the direct scheme
// run as a periodic batch with its result gates and the hybrid "PSO first"
// scheme, on the switching scenario of section 9.9, with the generated road
// bank and on a flat road; then every batch with its residuals and gates.
void runOnlineComparison(const Options& options) {
    constexpr double kDeg = 0.017453292519943295;
    stiffness_study::SensorConfig production;
    production.samplePeriod = 0.05;
    production.seed = 9000;
    const double gyroBias = stiffness_study::standstillGyroBias(production);
    tk::OnlineIdentifierConfig identifier;
    identifier.gradient.yawRateBias = gyroBias;
    identifier.lidarDelay = 0.25;
    identifier.prediction.lidarNoiseStd = production.lidarNoiseStd;
    identifier.prediction.lidarDelayJitterStd = 0.3 / std::sqrt(12.0);
    identifier.prediction.initialOffsets[1] = gyroBias;
    identifier.prediction.yawRateBiasStd = 0.02 * kDeg;
    tk::PeriodicDirectConfig periodic;
    periodic.direct.yawRateNoiseStd = production.yawRateNoiseStd;
    periodic.direct.accelerationNoiseStd = production.accelerationNoiseStd;
    periodic.direct.lidarNoiseStd = production.lidarNoiseStd;
    periodic.direct.lidarDelayJitterStd = 0.3 / std::sqrt(12.0);
    periodic.yawRateReference = gyroBias;
    const auto phases = stiffness_study::defaultSwitchingPhases(options.quick);

    std::ostringstream md;
    md << "# Online identification: identifier, periodic direct scheme and hybrid\n\n"
          "Phases: tractor alone, 18 t, tractor alone, 30 t; 20 Hz production sensors, no offline"
          " calibration, total-mass estimate 15 % high on arrival settling to 3 % high. The periodic"
          " direct scheme publishes a batch only if its accelerometer normalized residual is at most "
       << fixed(periodic.maximumAccelerometerResidual, 2)
       << " and the Gauss-Newton 1 sigma of every identified stiffness at most "
       << fixed(100.0 * periodic.maximumRelativeStd, 1)
       << " %; before its first published batch of a phase it publishes the start value. The hybrid"
          " (PSO first) publishes, within each phase, the updates of its own online identifier until"
          " the periodic scheme publishes a batch, then the periodic scheme's; its batches are those"
          " of the periodic scheme. First data-based result: an identifier update that used the"
          " regression or a window, a published batch. Compute time: wall time of the scheme's calls"
          " in the phase (the hybrid's is both members').\n\n"
          "| road | phase | scheme | 60 s: C1f / C1r / C2r err [%] | 60 s: 2 s lat [m] / phi [deg] |"
          " end: C1f / C1r / C2r err [%] | end: 2 s lat [m] / phi [deg] | truth stiffness lat / phi |"
          " first data-based result [s] | first published batch [s] | batches published / gated |"
          " segments kept [s] | batch time total / longest [s] | compute time [s] |\n"
          "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n";
    const auto errors = [](const stiffness_study::SwitchingPoint& p, bool coupled) {
        return signedFixed(p.error[0], 1) + " / " + signedFixed(p.error[1], 1) + " / " +
               (coupled ? signedFixed(p.error[2], 1) : std::string("-"));
    };
    const auto timeOf = [](double t) {
        return std::isfinite(t) ? fixed(t, 0) : std::string("-");
    };
    const double lowestCoefficient = periodic.direct.minimumCoefficient;
    const double highestCoefficient = periodic.direct.maximumCoefficient;
    std::ostringstream batchTable;
    batchTable << "\n## Periodic direct batches\n\n"
                  "Every batch of the periodic direct scheme above that ran to a result: time since the"
                  " coupling change, segments used, normalized residuals of the batch result"
                  " (yaw rate r, lidar phi with the semitrailer, accelerometer a), stiffness errors"
                  " of the batch result against the phase's truth, their Gauss-Newton 1 sigma,"
                  " accelerometer scale and bias, 2 s prediction with the batch result, cornering"
                  " coefficients C / W at the axle loads of the batch, whether one of them lies within"
                  " 5 % of the search box ["
               << fixed(lowestCoefficient, 0) << ", " << fixed(highestCoefficient, 0)
               << "] 1/rad (C / W <= " << fixed(1.05 * lowestCoefficient, 2) << " or >= "
               << fixed(0.95 * highestCoefficient, 2)
               << "), and the result gates (rho a <= "
               << fixed(periodic.maximumAccelerometerResidual, 2) << ", 1 sigma <= "
               << fixed(100.0 * periodic.maximumRelativeStd, 1)
               << " %): passed batches were published, gated ones were not.\n\n"
                  "| road | phase | batch | time [s] | segments | rho r / phi / a |"
                  " C1f / C1r / C2r err [%] | 1 sigma C1f / C1r / C2r [%] |"
                  " accel scale / bias [m/s^2] | 2 s lat [m] / phi [deg] |"
                  " C / W C1f / C1r / C2r [1/rad] | near box bound | gates |\n"
                  "|---|---|---|---|---|---|---|---|---|---|---|---|---|\n";
    stiffness_study::PlotSpec spec;
    spec.title = "Online C1r error: identifier, periodic direct batch with gates, hybrid";
    spec.xLabel = "time [s]";
    spec.yLabel = "published C1r error vs truth [%]";
    spec.yMinimum = -30.0;
    spec.yMaximum = 30.0;
    for (const bool flat : {false, true}) {
        const auto comparison = stiffness_study::runSwitchingComparison(
            phases, production, identifier, periodic, flat);
        const std::string road = flat ? "flat" : "bank as generated";
        const std::array<const stiffness_study::SwitchingResult*, 3> schemes{
            &comparison.identifier, &comparison.periodic, &comparison.hybrid};
        const std::array<const char*, 3> names{"online identifier", "periodic direct",
                                               "hybrid (PSO first)"};
        for (std::size_t p = 0; p < phases.size(); ++p) {
            for (std::size_t s = 0; s < schemes.size(); ++s) {
                const auto& ph = schemes[s]->phases[p];
                const bool batch = s > 0;
                md << "| " << road << " | " << ph.name << " | " << names[s] << " | "
                   << errors(ph.early, ph.coupled) << " | " << fixed(ph.early.lateral, 3) << " / "
                   << fixed(ph.early.articulation, 3) << " | " << errors(ph.end, ph.coupled) << " | "
                   << fixed(ph.end.lateral, 3) << " / " << fixed(ph.end.articulation, 3) << " | "
                   << fixed(ph.floorLateral, 3) << " / " << fixed(ph.floorArticulation, 3) << " | "
                   << timeOf(ph.firstData) << " | "
                   << (batch ? timeOf(ph.firstBatch) : std::string("-")) << " | "
                   << (batch ? std::to_string(ph.batches) + " / " + std::to_string(ph.gatedBatches)
                             : std::string("-"))
                   << " | "
                   << (batch ? std::to_string(ph.collectedSegments) + " / " + fixed(ph.collectedSeconds, 0)
                             : std::string("-"))
                   << " | "
                   << (batch ? fixed(ph.batchSeconds, 1) + " / " + fixed(ph.longestBatchSeconds, 1)
                             : std::string("-"))
                   << " | " << fixed(ph.computeSeconds, 1) << " |\n";
            }
        }
        for (std::size_t p = 0; p < phases.size(); ++p) {
            const auto& ph = comparison.periodic.phases[p];
            for (std::size_t b = 0; b < ph.batchResults.size(); ++b) {
                const auto& batch = ph.batchResults[b];
                const char* axle[3] = {"C1f", "C1r", "C2r"};
                const std::size_t axles = ph.coupled ? 3u : 2u;
                std::string near;
                for (std::size_t i = 0; i < axles; ++i) {
                    const double c = batch.coefficient[i];
                    if (c <= 1.05 * lowestCoefficient || c >= 0.95 * highestCoefficient) {
                        near += (near.empty() ? "" : ", ") + std::string(axle[i]) +
                                (c <= 1.05 * lowestCoefficient ? " low" : " high");
                    }
                }
                std::string gates;
                if (periodic.direct.useAccelerometer &&
                    !(batch.normalizedResidual[2] <= periodic.maximumAccelerometerResidual)) {
                    gates = "rho a";
                }
                for (std::size_t i = 0; i < axles; ++i) {
                    if (!(batch.relativeStd[i] <= periodic.maximumRelativeStd)) {
                        gates += (gates.empty() ? "1 sigma " : ", 1 sigma ") + std::string(axle[i]);
                    }
                }
                const auto& rho = batch.normalizedResidual;
                batchTable << "| " << road << " | " << p + 1 << " " << ph.name << " | " << b + 1
                           << " | " << fixed(batch.time, 0) << " | " << batch.segments << " | "
                           << fixed(rho[0], 3) << " / "
                           << (ph.coupled ? fixed(rho[1], 3) : std::string("-")) << " / "
                           << fixed(rho[2], 3) << " | " << errors(batch.result, ph.coupled)
                           << " | " << fixed(100.0 * batch.relativeStd[0], 2) << " / "
                           << fixed(100.0 * batch.relativeStd[1], 2) << " / "
                           << (ph.coupled ? fixed(100.0 * batch.relativeStd[2], 2) : std::string("-"))
                           << " | " << fixed(batch.accelerometerScale, 3) << " / "
                           << signedFixed(batch.accelerometerBias, 3)
                           << " | " << fixed(batch.result.lateral, 3) << " / "
                           << fixed(batch.result.articulation, 3) << " | "
                           << fixed(batch.coefficient[0], 2) << " / "
                           << fixed(batch.coefficient[1], 2) << " / "
                           << (ph.coupled ? fixed(batch.coefficient[2], 2) : std::string("-"))
                           << " | " << (near.empty() ? "no" : "yes: " + near) << " | "
                           << (batch.passed ? std::string("passed") : "gated: " + gates) << " |\n";
            }
        }
        const std::array<const char*, 3> labels{"identifier", "periodic direct", "hybrid"};
        const std::array<const char*, 3> colors{"#1f77b4", "#d62728", "#2ca02c"};
        for (std::size_t s = 0; s < schemes.size(); ++s) {
            spec.series.push_back({std::string(labels[s]) + ", " + road, schemes[s]->time,
                                   schemes[s]->rear, colors[s], flat});
        }
        std::cout << "  online comparison, " << road << " done\n";
    }
    md << batchTable.str();
    const std::string figures = options.figuresDirectory + "/";
    stiffness_study::writeSvgPlot(figures + "stiffness_online_comparison.svg", spec);
    std::ofstream(options.outputDirectory + "/online_comparison.md") << md.str();
    std::cout << '\n' << md.str();
}

int main(int argc, char** argv) {
    const auto options = parse(argc, argv);
    if (options.online) {
        fs::create_directories(options.outputDirectory);
        fs::create_directories(options.figuresDirectory);
        runOnlineComparison(options);
        return 0;
    }
    if (options.sensitivity) {
        fs::create_directories(options.outputDirectory);
        if (options.ablation) {
            runAblationRobustness(options);
        } else if (options.direct) {
            runDirectSensitivity(options);
        } else {
            runSensitivity(options);
        }
        return 0;
    }
    fs::create_directories(options.outputDirectory);
    fs::create_directories(options.figuresDirectory);
    const auto started = std::chrono::steady_clock::now();
    std::cout << "scheme benchmark -> " << options.outputDirectory << '\n';

    const std::vector<DatasetSpec> specs{
        {"18 t #1", 18000.0, 1, 31},
        {"18 t #2", 18000.0, 101, 41},
        {"18 t #3", 18000.0, 201, 51},
        {"30 t #1", 30000.0, 1, 31},
    };
    std::vector<std::vector<Row>> perDataset(specs.size());
    std::mutex logMutex;
    std::size_t next = 0;
    std::mutex queueMutex;
    const auto worker = [&] {
        for (;;) {
            std::size_t index = 0;
            {
                std::lock_guard<std::mutex> lock(queueMutex);
                if (next >= specs.size()) {
                    return;
                }
                index = next++;
            }
            perDataset[index] = runDataset(specs[index], options.quick, options.linear,
                                           options.direct, options.ablation, logMutex);
        }
    };
    std::vector<std::thread> pool;
    for (unsigned t = 0; t < std::min<unsigned>(options.threads,
                                                static_cast<unsigned>(specs.size()));
         ++t) {
        pool.emplace_back(worker);
    }
    for (auto& thread : pool) {
        thread.join();
    }

    std::vector<Row> rows;
    for (const auto& d : perDataset) {
        rows.insert(rows.end(), d.begin(), d.end());
    }
    {
        std::ofstream csv(options.outputDirectory + "/schemes.csv");
        csv << "dataset,id,name,valid,err_C1f_pct,err_C1r_pct,err_C2r_pct,rms_pct,K1_deg,K2_deg,"
               "l_deg,lidar_delay_s,lateral_2s_m,articulation_2s_deg,seconds,evaluations,note\n";
        for (const auto& r : rows) {
            csv << '"' << r.dataset << "\"," << r.result.id << ",\"" << r.result.name << "\","
                << r.result.valid << ',' << r.error[0] << ',' << r.error[1] << ',' << r.error[2]
                << ',' << r.rms << ',' << r.result.coordinates.understeerGradient * kToDeg << ','
                << r.result.coordinates.articulationGradient * kToDeg << ','
                << r.result.coordinates.slipLevel * kToDeg << ',' << r.result.lidarDelay << ','
                << r.lateral << ',' << r.articulation << ',' << r.result.seconds << ','
                << r.result.evaluations << ",\"" << r.result.note << "\"\n";
        }
    }

    // Aggregate over datasets, keeping the order of the first dataset.
    std::vector<Aggregate> table;
    std::map<std::string, std::size_t> index;
    for (const auto& r : rows) {
        auto it = index.find(r.result.id);
        if (it == index.end()) {
            it = index.emplace(r.result.id, table.size()).first;
            table.push_back({});
            table.back().id = r.result.id;
            table.back().name = r.result.name;
        }
        auto& a = table[it->second];
        a.seconds += r.result.seconds;
        if (!r.result.valid) {
            ++a.invalid;
            continue;
        }
        for (int i = 0; i < 3; ++i) {
            a.absolute[i] += std::abs(r.error[i]);
            a.worst = std::max(a.worst, std::abs(r.error[i]));
        }
        a.rms += r.rms;
        a.lateral += r.lateral;
        a.articulation += r.articulation;
        ++a.count;
    }
    for (auto& a : table) {
        const double n = static_cast<double>(std::max<std::size_t>(a.count, 1));
        for (double& v : a.absolute) {
            v /= n;
        }
        a.rms /= n;
        a.lateral /= n;
        a.articulation /= n;
        a.seconds /= static_cast<double>(a.count + a.invalid);
    }
    double truthLateral = 0.0;
    double truthArticulation = 0.0;
    for (const auto& r : rows) {
        truthLateral += r.truthLateral;
        truthArticulation += r.truthArticulation;
    }
    truthLateral /= static_cast<double>(rows.size());
    truthArticulation /= static_cast<double>(rows.size());

    std::ostringstream md;
    md << "# Scheme benchmark\n\n";
    md << "Datasets:";
    for (const auto& s : specs) {
        md << ' ' << s.name << ';';
    }
    md << " test-track campaign of docs/5 section 7.1 at 50 Hz, lidar 0.5 deg, 100-400 ms"
          " delay with arrival time only. Errors are against the linearized truth; the"
          " prediction errors are 2 s open-loop RMS on held-out runs (truth stiffness: "
       << fixed(truthLateral, 3) << " m, " << fixed(truthArticulation, 3) << " deg).\n\n";
    md << "| id | scheme | mean abs err C1f / C1r / C2r [%] | mean RMS [%] | worst [%] | lateral 2 s [m]"
          " | phi 2 s [deg] | time [s] | invalid |\n";
    md << "|---|---|---|---|---|---|---|---|---|\n";
    for (const auto& a : table) {
        md << "| " << a.id << " | " << a.name << " | " << fixed(a.absolute[0], 2) << " / "
           << fixed(a.absolute[1], 2) << " / " << fixed(a.absolute[2], 2) << " | "
           << fixed(a.rms, 2) << " | " << fixed(a.worst, 2) << " | " << fixed(a.lateral, 3)
           << " | " << fixed(a.articulation, 3) << " | " << fixed(a.seconds, 1) << " | "
           << a.invalid << " |\n";
    }
    md << "\nPer dataset (signed errors C1f / C1r / C2r [%]):\n\n| id |";
    for (const auto& s : specs) {
        md << ' ' << s.name << " |";
    }
    md << "\n|---|";
    for (std::size_t i = 0; i < specs.size(); ++i) {
        md << "---|";
    }
    md << '\n';
    for (const auto& a : table) {
        md << "| " << a.id << " |";
        for (const auto& s : specs) {
            for (const auto& r : rows) {
                if (r.dataset == s.name && r.result.id == a.id) {
                    if (r.result.valid) {
                        md << ' ' << signedFixed(r.error[0], 1) << " / " << signedFixed(r.error[1], 1)
                           << " / " << signedFixed(r.error[2], 1);
                    } else {
                        md << " invalid";
                    }
                }
            }
            md << " |";
        }
        md << '\n';
    }
    const double total =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    md << "\nTotal wall time: " << fixed(total, 1) << " s\n";
    {
        std::ofstream file(options.outputDirectory + "/summary.md");
        file << md.str();
    }
    std::cout << '\n' << md.str();

    stiffness_study::BarSpec bars;
    bars.title = "Stiffness error per scheme, mean over 4 campaigns";
    bars.yLabel = "mean |error| vs linearized truth [%]";
    bars.yMaximum = 20.0;
    stiffness_study::BarSeries front{"C1f", {}, "#1f77b4"};
    stiffness_study::BarSeries rear{"C1r", {}, "#ff7f0e"};
    stiffness_study::BarSeries semitrailer{"C2r", {}, "#2ca02c"};
    for (const auto& a : table) {
        bars.categories.push_back(a.id);
        front.values.push_back(a.count > 0 ? a.absolute[0] : std::nan(""));
        rear.values.push_back(a.count > 0 ? a.absolute[1] : std::nan(""));
        semitrailer.values.push_back(a.count > 0 ? a.absolute[2] : std::nan(""));
    }
    bars.series = {front, rear, semitrailer};
    stiffness_study::writeSvgBars(options.figuresDirectory + "/stiffness_schemes_error.svg", bars);

    stiffness_study::BarSpec prediction;
    prediction.title = "2 s open-loop prediction on held-out runs, mean over 4 campaigns";
    prediction.yLabel = "lateral RMS [cm] / articulation RMS [0.01 deg]";
    prediction.yMaximum = 12.0;
    stiffness_study::BarSeries lateral{"lateral [cm]", {}, "#9467bd"};
    stiffness_study::BarSeries articulation{"articulation [0.01 deg]", {}, "#8c564b"};
    for (const auto& a : table) {
        prediction.categories.push_back(a.id);
        lateral.values.push_back(a.count > 0 ? 100.0 * a.lateral : std::nan(""));
        articulation.values.push_back(a.count > 0 ? 100.0 * a.articulation : std::nan(""));
    }
    prediction.categories.push_back("truth");
    lateral.values.push_back(100.0 * truthLateral);
    articulation.values.push_back(100.0 * truthArticulation);
    prediction.series = {lateral, articulation};
    stiffness_study::writeSvgBars(options.figuresDirectory + "/stiffness_schemes_prediction.svg",
                                  prediction);
    return 0;
}
