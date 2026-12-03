// Cornering-stiffness study on the truth simulator (docs/5, chapters 8 and 9,
// appendix B.7).
//
//   truck_stiffness_study [--out DIR] [--figures DIR] [--quick]
//
// Simulates test-track campaigns for two semitrailer loads and two lidar noise
// levels, runs the recommended direct calibration and the high-accuracy
// pipeline (prior A, regression B, swarm C, scoring D, multi-step E), scores
// 2 s open-loop predictions on separate validation runs, replays a highway
// drive through the online adapter, and writes CSV files, a Markdown summary
// and SVG figures. Every random number comes from seeded DeterministicRandom
// streams, so the output is identical on every toolchain.
#include "campaign.hpp"
#include "manoeuvres.hpp"
#include "online_switching.hpp"
#include "sensor_model.hpp"
#include "svg_plot.hpp"
#include "truth_vehicle.hpp"

#include "truck_model/deterministic_random.hpp"
#include "truck_model/linear_discretization.hpp"
#include "truck_model/online_stiffness_adapter.hpp"
#include "truck_model/stiffness_direct_calibration.hpp"
#include "truck_model/stiffness_identification.hpp"
#include "truck_model/stiffness_model.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

namespace fs = std::filesystem;
namespace model = truck_model;
using stiffness_study::Dataset;
using stiffness_study::HorizonErrors;
using stiffness_study::ManoeuvreProfile;
using stiffness_study::predictionErrors;
using stiffness_study::standstillGyroBias;
using stiffness_study::SensorConfig;
using stiffness_study::SimulatedRun;
using stiffness_study::TruthVehicle;

constexpr double kDeg = 0.017453292519943295;
constexpr double kToDeg = 57.29577951308232;

struct Options {
    std::string outputDirectory;
    std::string figuresDirectory;
    bool quick{false};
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
        } else {
            std::cerr << "usage: truck_stiffness_study [--out DIR] [--figures DIR] [--quick]\n";
            std::exit(2);
        }
    }
    if (options.outputDirectory.empty()) {
        const std::time_t now = std::time(nullptr);
        std::tm local{};
#if defined(_MSC_VER)
        localtime_s(&local, &now);
#else
        local = *std::localtime(&now);
#endif
        std::ostringstream name;
        name << "runs/stiffness_study_" << std::put_time(&local, "%Y%m%d_%H%M%S");
        options.outputDirectory = name.str();
    }
    if (options.figuresDirectory.empty()) {
        options.figuresDirectory = options.outputDirectory + "/figures";
    }
    return options;
}

double percent(double estimate, double truth) {
    return 100.0 * (estimate / truth - 1.0);
}

std::string kn(double stiffness) {
    std::ostringstream text;
    text << std::fixed << std::setprecision(1) << stiffness / 1000.0;
    return text.str();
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

struct CaseResult {
    std::string name;
    model::Parameters vehicle;
    SensorConfig sensors;
    model::CorneringStiffness truth;
    model::StiffnessCoordinates truthCoordinates;
    model::CalibrationResult calibration;      // high-accuracy pipeline
    model::DirectCalibrationResult direct;     // recommended scheme
    double seconds{};
    double directSeconds{};
    double dataSeconds{};
};

model::DirectCalibrationConfig directConfigFor(const SensorConfig& sensors) {
    model::DirectCalibrationConfig config;
    config.yawRateNoiseStd = sensors.yawRateNoiseStd;
    config.accelerationNoiseStd = sensors.accelerationNoiseStd;
    config.lidarNoiseStd = sensors.lidarNoiseStd;
    config.lidarDelayJitterStd =
        (sensors.lidarDelayMaximum - sensors.lidarDelayMinimum) / std::sqrt(12.0);
    config.imuLeverArm = sensors.imuLeverArm;
    return config;
}

double secondsSince(const std::chrono::steady_clock::time_point& start) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

model::CorneringStiffness sigmaOf(const model::Matrix<3, 3>& covariance) {
    return {std::sqrt(covariance[0][0]), std::sqrt(covariance[1][1]),
            std::sqrt(covariance[2][2])};
}

// Stiffness standard deviations of a coordinate covariance, J Sigma J^T. (S17)
model::CorneringStiffness stiffnessSigma(const model::AxleLoads& loads,
                                         const model::StiffnessCoordinates& coordinates,
                                         const model::Matrix<3, 3>& covariance) {
    const auto jacobian = model::stiffnessJacobian(loads, coordinates);
    model::Matrix<3, 3> mapped{};
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            for (std::size_t k = 0; k < 3; ++k) {
                for (std::size_t l = 0; l < 3; ++l) {
                    mapped[i][j] += jacobian[i][k] * covariance[k][l] * jacobian[j][l];
                }
            }
        }
    }
    return sigmaOf(mapped);
}

}  // namespace

int main(int argc, char** argv) {
    const auto options = parse(argc, argv);
    fs::create_directories(options.outputDirectory);
    fs::create_directories(options.figuresDirectory);
    const auto started = std::chrono::steady_clock::now();
    std::cout << "stiffness study -> " << options.outputDirectory << '\n';

    SensorConfig testTrackSensors;
    testTrackSensors.samplePeriod = 0.02;  // 50 Hz logging on the track (appendix B.7.3)
    const std::vector<double> speeds{10.0, 15.0, 20.0};

    struct CaseSpec {
        std::string name;
        double semitrailerMass;
        double lidarNoise;
    };
    const std::vector<CaseSpec> specs{
        {"nominal 18 t, lidar 0.5 deg", 18000.0, 0.5 * kDeg},
        {"nominal 18 t, lidar 3.5 deg", 18000.0, 3.5 * kDeg},
        {"heavy 30 t, lidar 0.5 deg", 30000.0, 0.5 * kDeg},
    };

    std::vector<CaseResult> cases;
    std::vector<Dataset> datasets;
    for (const auto& spec : specs) {
        const auto clock = std::chrono::steady_clock::now();
        CaseResult result;
        result.name = spec.name;
        result.vehicle = stiffness_study::studyGeometry(spec.semitrailerMass);
        const TruthVehicle truth(stiffness_study::defaultTruthVehicle(result.vehicle));
        result.truth = truth.linearizedStiffness();
        result.truthCoordinates = model::coordinatesFromStiffness(
            model::staticAxleLoads(result.vehicle), result.truth);
        auto sensors = testTrackSensors;
        sensors.lidarNoiseStd = spec.lidarNoise;
        result.sensors = sensors;
        auto data = stiffness_study::testTrackCampaign(truth, sensors, speeds, options.quick);
        for (const auto& run : data.runs) {
            result.dataSeconds += run.segment.samples.back().time;
        }
        // Swarm on the 15 m/s sine and pseudo-random runs (indices 5 and 6).
        const auto config = stiffness_study::studyCalibrationConfig(
            sensors, stiffness_study::standstillGyroBias(sensors), {5, 6});
        result.calibration =
            model::calibrateCorneringStiffness(result.vehicle, data.segments, config);
        result.seconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - clock).count();
        std::cout << "  " << spec.name << ": C1f " << kn(result.calibration.stiffness.tractorFront)
                  << " (truth " << kn(result.truth.tractorFront) << "), C1r "
                  << kn(result.calibration.stiffness.tractorRear) << " (" << kn(result.truth.tractorRear)
                  << "), C2r " << kn(result.calibration.stiffness.semitrailer) << " ("
                  << kn(result.truth.semitrailer) << ") kN/rad, delay "
                  << fixed(result.calibration.lidarDelay, 3) << " s, " << fixed(result.seconds, 1)
                  << " s\n";
        const auto directClock = std::chrono::steady_clock::now();
        result.direct = model::calibrateCorneringStiffnessDirect(result.vehicle, data.segments,
                                                                 directConfigFor(sensors));
        result.directSeconds = secondsSince(directClock);
        std::cout << "  " << spec.name << " (direct): C1f " << kn(result.direct.stiffness.tractorFront)
                  << ", C1r " << kn(result.direct.stiffness.tractorRear) << ", C2r "
                  << kn(result.direct.stiffness.semitrailer) << " kN/rad, delay "
                  << fixed(result.direct.lidarDelay, 3) << " s, " << fixed(result.directSeconds, 1)
                  << " s\n";
        cases.push_back(result);
        datasets.push_back(std::move(data));
    }

    // ---- Same nominal campaign identified with the single-axle (K27) model,
    // i.e. without the semitrailer group term (section 3.4).
    model::CalibrationResult singleAxle;
    double singleAxleSeconds = 0.0;
    {
        const auto clock = std::chrono::steady_clock::now();
        auto vehicle = cases.front().vehicle;
        vehicle.semitrailerGroupRadius = 0.0;
        const auto config =
            stiffness_study::studyCalibrationConfig(
                testTrackSensors, stiffness_study::standstillGyroBias(testTrackSensors), {5, 6});
        singleAxle =
            model::calibrateCorneringStiffness(vehicle, datasets.front().segments, config);
        singleAxleSeconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - clock).count();
        std::cout << "  nominal, single-axle K27: C1f " << kn(singleAxle.stiffness.tractorFront)
                  << ", C1r " << kn(singleAxle.stiffness.tractorRear) << ", C2r "
                  << kn(singleAxle.stiffness.semitrailer) << " kN/rad\n";
    }
    model::DirectCalibrationResult singleAxleDirect;
    {
        auto vehicle = cases.front().vehicle;
        vehicle.semitrailerGroupRadius = 0.0;
        singleAxleDirect = model::calibrateCorneringStiffnessDirect(
            vehicle, datasets.front().segments, directConfigFor(testTrackSensors));
        std::cout << "  nominal, single-axle K27 (direct): C1f "
                  << kn(singleAxleDirect.stiffness.tractorFront) << ", C1r "
                  << kn(singleAxleDirect.stiffness.tractorRear) << ", C2r "
                  << kn(singleAxleDirect.stiffness.semitrailer) << " kN/rad\n";
    }

    // ---- Method comparison on the nominal 0.5 deg case.
    const auto& nominal = cases.front();
    const auto loads = model::staticAxleLoads(nominal.vehicle);
    model::CorneringStiffness gradientOnly = nominal.calibration.prior.stiffness;
    {
        auto c = nominal.calibration.prior.coordinates;
        if (nominal.calibration.gradients.steering.valid) {
            c.understeerGradient = nominal.calibration.gradients.steering.gradient;
        }
        if (nominal.calibration.gradients.articulation.valid) {
            c.articulationGradient = nominal.calibration.gradients.articulation.gradient;
        }
        if (model::coordinatesAdmissible(c)) {
            gradientOnly = model::stiffnessFromCoordinates(loads, c);
        }
    }
    struct Method {
        std::string label;
        model::CorneringStiffness stiffness;
        std::string color;
        bool dashed;
        bool groupTerm;
        bool plotted;
    };
    const std::vector<Method> methods{
        {"repo default (K27)", model::stiffnessOf(nominal.vehicle), "#d62728", false, false, true},
        {"prior A", nominal.calibration.prior.stiffness, "#ff7f0e", false, true, true},
        {"B + A", gradientOnly, "#9467bd", false, true, false},
        {"direct, single-axle K27", singleAxleDirect.stiffness, "#8c564b", true, false, true},
        {"direct (recommended)", nominal.direct.stiffness, "#e377c2", false, true, true},
        {"A+B+C+D+E, single-axle K27", singleAxle.stiffness, "#7f7f7f", true, false, false},
        {"A+B+C+D (stage D only)",
         model::stiffnessFromCoordinates(loads, nominal.calibration.predictionErrorCoordinates),
         "#17becf", true, true, false},
        {"A+B+C+D+E (pipeline)", nominal.calibration.stiffness, "#1f77b4", false, true, true},
        {"truth (linearized)", nominal.truth, "#2ca02c", true, true, true},
    };

    const TruthVehicle nominalTruth(stiffness_study::defaultTruthVehicle(nominal.vehicle));
    auto validationSensors = testTrackSensors;
    validationSensors.seed = 5000;
    const auto flat =
        stiffness_study::validationCampaign(nominalTruth, validationSensors, options.quick);
    Dataset highway;
    {
        auto sensors = validationSensors;
        sensors.samplePeriod = 0.05;
        sensors.seed = 6000;
        highway.runs.push_back(stiffness_study::simulateRun(
            nominalTruth,
            stiffness_study::highwayDrive(nominalTruth, options.quick ? 120.0 : 300.0, 21),
            sensors));
    }
    std::vector<HorizonErrors> flatErrors;
    std::vector<HorizonErrors> highwayErrors;
    for (const auto& method : methods) {
        auto p = model::withStiffness(nominal.vehicle, method.stiffness);
        if (!method.groupTerm) {
            p.semitrailerGroupRadius = 0.0;
        }
        flatErrors.push_back(predictionErrors(flat.runs, p, 2.0, 0.5));
        highwayErrors.push_back(predictionErrors(highway.runs, p, 2.0, 0.5));
    }

    // ---- Online adapter on a heavy-semitrailer highway drive.
    const auto& heavy = cases.back();
    const TruthVehicle heavyTruth(stiffness_study::defaultTruthVehicle(heavy.vehicle));
    SensorConfig production;
    production.samplePeriod = 0.05;
    production.seed = 9000;
    const double onlineDuration = options.quick ? 400.0 : 1200.0;
    const auto drive = stiffness_study::simulateRun(
        heavyTruth, stiffness_study::highwayDrive(heavyTruth, onlineDuration, 99), production);
    const double gyroBias = standstillGyroBias(production);
    struct OnlineTrace {
        std::string label;
        std::vector<double> time;
        std::vector<double> front;
        std::vector<double> rear;
        std::vector<double> semitrailer;
        std::vector<double> understeer;
        std::vector<double> articulation;
        std::size_t publications{};
        std::size_t windowSolves{};
        std::size_t windowAccepted{};
        model::Parameters final{};
    };
    // Accelerometer scale and bias and lidar delay come from the offline
    // calibration the replay starts from, or are nominal without one.
    struct OfflineSensors {
        double accelerometerScale;
        double accelerometerBias;
        double lidarDelay;
    };
    const OfflineSensors directSensors{nominal.direct.accelerometerScale,
                                       nominal.direct.accelerometerBias, nominal.direct.lidarDelay};
    const OfflineSensors pipelineSensors{nominal.calibration.accelerometerScale,
                                         nominal.calibration.accelerometerBias,
                                         nominal.calibration.lidarDelay};
    // `trip`: the vehicle the adapter is told for this trip (a payload
    // estimate), the true heavy one by default.
    const auto replay = [&](const std::string& label, const model::Parameters& startVehicle,
                            const model::StiffnessCoordinates& start,
                            const model::Matrix<3, 3>& covariance, const OfflineSensors& offline,
                            bool windows = true, const model::Parameters* trip = nullptr) {
        model::OnlineAdapterConfig config;
        config.gradient.forgettingTime = 600.0;
        config.gradient.yawRateBias = gyroBias;
        config.gradient.accelerometerScale = offline.accelerometerScale;
        config.gradient.accelerometerBias = offline.accelerometerBias;
        config.lidarDelay = std::clamp(offline.lidarDelay, 0.0, 0.6);
        config.windowEnabled = windows;
        // Public road: bank changes along the route (section 9.4).
        config.prediction.disturbanceDensity = 2.0e-3;
        config.prediction.lidarNoiseStd = production.lidarNoiseStd;
        config.prediction.lidarDelayJitterStd = 0.3 / std::sqrt(12.0);
        config.prediction.accelerometerScale = offline.accelerometerScale;
        config.prediction.initialOffsets[1] = gyroBias;
        config.prediction.initialOffsets[2] = offline.accelerometerBias;
        config.prediction.yawRateBiasStd = 0.02 * kDeg;
        model::OnlineCorneringStiffnessAdapter adapter(startVehicle, start, covariance, config);
        // The payload of this trip is entered before driving off (S40).
        adapter.setVehicle(trip != nullptr ? *trip : heavy.vehicle);
        OnlineTrace trace;
        trace.label = label;
        std::size_t next = 0;
        double lastRecord = -1.0;
        for (const auto& sample : drive.segment.samples) {
            adapter.addSample(sample);
            while (next < drive.segment.lidar.size() &&
                   drive.segment.lidar[next].arrivalTime <= sample.time) {
                adapter.addLidar(drive.segment.lidar[next++]);
            }
            adapter.poll(sample.time);
            if (sample.time - lastRecord >= 1.0) {
                lastRecord = sample.time;
                const auto& status = adapter.status();
                trace.time.push_back(sample.time);
                trace.front.push_back(percent(status.stiffness.tractorFront, heavy.truth.tractorFront));
                trace.rear.push_back(percent(status.stiffness.tractorRear, heavy.truth.tractorRear));
                trace.semitrailer.push_back(percent(status.stiffness.semitrailer, heavy.truth.semitrailer));
                trace.understeer.push_back(status.coordinates.understeerGradient * kToDeg);
                trace.articulation.push_back(status.coordinates.articulationGradient * kToDeg);
            }
        }
        trace.publications = adapter.status().publications;
        trace.windowSolves = adapter.status().windowSolves;
        trace.windowAccepted = adapter.status().windowAccepted;
        trace.final = adapter.parameters();
        return trace;
    };
    // Offline calibration of the nominal semitrailer, reused at the heavy load:
    // the coordinates are load-robust, the loads come from the payload.
    const auto heavyPrior = model::buildStiffnessPrior(heavy.vehicle, {});
    auto directCovariance = nominal.direct.coordinateCovariance;
    for (const auto& row : directCovariance) {
        for (const double v : row) {
            if (!std::isfinite(v)) {
                directCovariance = nominal.calibration.prior.coordinateCovariance;
            }
        }
    }
    const auto fromNominal = replay("start: 18 t direct calibration", nominal.vehicle,
                                    nominal.direct.coordinates, directCovariance, directSensors);
    const auto fromPipeline = replay("start: 18 t pipeline calibration", nominal.vehicle,
                                     nominal.calibration.coordinates,
                                     nominal.calibration.coordinateCovariance, pipelineSensors);
    const auto fromPrior = replay("start: prior A", heavy.vehicle, heavyPrior.coordinates,
                                  heavyPrior.coordinateCovariance, directSensors);
    // Without any offline calibration: nominal accelerometer and lidar delay;
    // also without window solves, and with the payload estimate 10 % off.
    const OfflineSensors nominalSensors{1.0, 0.0, 0.25};
    const auto fromPriorNominal = replay("start: prior A, nominal sensors", heavy.vehicle,
                                         heavyPrior.coordinates, heavyPrior.coordinateCovariance,
                                         nominalSensors);
    const auto fromPriorNoWindows =
        replay("start: prior A, nominal sensors, no window solves", heavy.vehicle,
               heavyPrior.coordinates, heavyPrior.coordinateCovariance, nominalSensors, false);
    const auto lighter = stiffness_study::studyGeometry(0.9 * heavy.vehicle.m2);
    const auto heavier = stiffness_study::studyGeometry(1.1 * heavy.vehicle.m2);
    const auto lighterPrior = model::buildStiffnessPrior(lighter, {});
    const auto heavierPrior = model::buildStiffnessPrior(heavier, {});
    const auto fromPriorLighter =
        replay("start: prior A, nominal sensors, m2 stated -10 %", lighter, lighterPrior.coordinates,
               lighterPrior.coordinateCovariance, nominalSensors, true, &lighter);
    const auto fromPriorHeavier =
        replay("start: prior A, nominal sensors, m2 stated +10 %", heavier, heavierPrior.coordinates,
               heavierPrior.coordinateCovariance, nominalSensors, true, &heavier);
    const std::vector<const OnlineTrace*> onlineTraces{
        &fromNominal, &fromPipeline, &fromPrior, &fromPriorNominal, &fromPriorNoWindows,
        &fromPriorLighter, &fromPriorHeavier};
    auto heavyValidationSensors = validationSensors;
    const auto heavyValidation =
        stiffness_study::validationCampaign(heavyTruth, heavyValidationSensors, options.quick);
    const auto onlineFloor = predictionErrors(heavyValidation.runs,
                                              heavyTruth.equivalentParameters(15.0), 2.0, 0.5);
    std::vector<stiffness_study::HorizonErrors> onlinePredictions;
    for (const auto* trace : onlineTraces) {
        onlinePredictions.push_back(predictionErrors(heavyValidation.runs, trace->final, 2.0, 0.5));
    }

    // ---- Coupling state and payload (sections 9.2 and 9.7). Truth of the
    // tractor alone and with three payloads.
    struct ConfigurationRow {
        std::string name;
        bool coupled{};
        model::AxleLoads loads;
        model::CorneringStiffness stiffness;
        double understeer{};    // K1 [deg/(m/s^2)]
        double articulation{};  // K2 [deg/(m/s^2)]
    };
    std::vector<ConfigurationRow> configurationRows;
    {
        const auto geometry = stiffness_study::studyGeometry(18000.0);
        const TruthVehicle alone(stiffness_study::defaultTruthTractor(geometry));
        ConfigurationRow row;
        row.name = "tractor alone";
        row.loads = model::tractorOnlyAxleLoads(geometry);
        row.stiffness = alone.linearizedStiffness();
        row.understeer = (row.loads.tractorFront / (model::kStiffnessGravity * row.stiffness.tractorFront) -
                          row.loads.tractorRear / (model::kStiffnessGravity * row.stiffness.tractorRear)) *
                         kToDeg;
        configurationRows.push_back(row);
        for (const double m2 : {7000.0, 18000.0, 30000.0}) {
            const auto vehicle = stiffness_study::studyGeometry(m2);
            const TruthVehicle truth(stiffness_study::defaultTruthVehicle(vehicle));
            ConfigurationRow coupledRow;
            coupledRow.name = "semitrailer " + fixed(m2 / 1000.0, 0) + " t";
            coupledRow.coupled = true;
            coupledRow.loads = model::staticAxleLoads(vehicle);
            coupledRow.stiffness = truth.linearizedStiffness();
            const auto c = model::coordinatesFromStiffness(coupledRow.loads, coupledRow.stiffness);
            coupledRow.understeer = c.understeerGradient * kToDeg;
            coupledRow.articulation = c.articulationGradient * kToDeg;
            configurationRows.push_back(coupledRow);
        }
    }
    // The 18 t stiffness reused for the tractor alone; C1f with the fifth
    // wheel 0.4 m ahead of the drive axle.
    double reusedUndersteer = 0.0;
    std::array<double, 2> reusedGainError{};
    double fifthWheelFrontChange = 0.0;
    {
        const auto& alone = configurationRows.front();
        const auto& loaded = configurationRows[2];
        const auto geometry = stiffness_study::studyGeometry(18000.0);
        const double g = model::kStiffnessGravity;
        const double reused = alone.loads.tractorFront / (g * loaded.stiffness.tractorFront) -
                              alone.loads.tractorRear / (g * loaded.stiffness.tractorRear);
        reusedUndersteer = reused * kToDeg;
        const double truth = alone.understeer / kToDeg;
        const double reusedBase =
            model::tractorOnlyEquivalentWheelbase(model::withStiffness(geometry, loaded.stiffness));
        const double truthBase =
            model::tractorOnlyEquivalentWheelbase(model::withStiffness(geometry, alone.stiffness));
        for (std::size_t i = 0; i < 2; ++i) {
            const double u = i == 0 ? 15.0 : 20.0;
            reusedGainError[i] = percent(u * u / (reusedBase + reused * u * u),
                                         u * u / (truthBase + truth * u * u));
        }
        auto lead = stiffness_study::studyGeometry(30000.0);
        lead.d1 = lead.b1 - 0.4;
        auto leadAlone = stiffness_study::studyGeometry(18000.0);
        leadAlone.d1 = leadAlone.b1 - 0.4;
        const TruthVehicle leadLoaded(stiffness_study::defaultTruthVehicle(lead));
        const TruthVehicle leadTractor(stiffness_study::defaultTruthTractor(leadAlone));
        fifthWheelFrontChange = percent(leadLoaded.linearizedStiffness().tractorFront,
                                        leadTractor.linearizedStiffness().tractorFront);
    }
    // The 30 t campaign identified by the direct scheme with mis-stated
    // semitrailer parameters; predictions use the same stated parameters.
    struct Misstated {
        std::string label;
        model::Parameters stated;
        model::DirectCalibrationResult result;
        stiffness_study::HorizonErrors identified;
        stiffness_study::HorizonErrors unchanged;  // stated parameters, true stiffness
    };
    std::vector<Misstated> misstated;
    {
        const auto add = [&](const std::string& label, model::Parameters stated) {
            misstated.push_back({label, stated, {}, {}, {}});
        };
        add("m2 stated -10 %", stiffness_study::studyGeometry(0.9 * heavy.vehicle.m2));
        add("m2 stated +10 %", stiffness_study::studyGeometry(1.1 * heavy.vehicle.m2));
        auto p = heavy.vehicle;
        p.a2 -= 0.5;
        p.b2 += 0.5;
        add("CG stated 0.5 m forward", p);
        p = heavy.vehicle;
        p.a2 += 0.5;
        p.b2 -= 0.5;
        add("CG stated 0.5 m rearward", p);
        p = heavy.vehicle;
        p.iz2 *= 0.8;
        add("I2 stated -20 %", p);
        p = heavy.vehicle;
        p.iz2 *= 1.2;
        add("I2 stated +20 %", p);
        add("payload not updated (stated 18 t)", stiffness_study::studyGeometry(18000.0));
        // Two at a time: each calibration holds its own model caches.
        std::atomic<std::size_t> next{0};
        std::vector<std::thread> pool;
        for (int worker = 0; worker < 2; ++worker) {
            pool.emplace_back([&] {
                for (std::size_t i = next++; i < misstated.size(); i = next++) {
                    auto& m = misstated[i];
                    m.result = model::calibrateCorneringStiffnessDirect(
                        m.stated, datasets.back().segments, directConfigFor(heavy.sensors));
                    m.identified = predictionErrors(
                        heavyValidation.runs, model::withStiffness(m.stated, m.result.stiffness), 2.0, 0.5);
                    m.unchanged = predictionErrors(
                        heavyValidation.runs, model::withStiffness(m.stated, heavy.truth), 2.0, 0.5);
                }
            });
        }
        for (auto& thread : pool) {
            thread.join();
        }
    }

    // ---- Online identifier across coupling changes, no offline calibration
    // (section 9.9): nominal accelerometer and lidar delay, standstill gyro
    // bias, public-road disturbance level.
    model::OnlineIdentifierConfig switchingConfig;
    switchingConfig.gradient.yawRateBias = gyroBias;
    switchingConfig.lidarDelay = 0.25;
    switchingConfig.prediction.disturbanceDensity = 2.0e-3;
    switchingConfig.prediction.lidarNoiseStd = production.lidarNoiseStd;
    switchingConfig.prediction.lidarDelayJitterStd = 0.3 / std::sqrt(12.0);
    switchingConfig.prediction.initialOffsets[1] = gyroBias;
    switchingConfig.prediction.yawRateBiasStd = 0.02 * kDeg;
    const auto switchingPhases = stiffness_study::defaultSwitchingPhases(options.quick);
    const auto switching =
        stiffness_study::runSwitchingScenario(switchingPhases, production, switchingConfig);

    // ---- Cost profile along the slip level (identifiability, appendix B.7.2).
    std::vector<double> levelAxis;
    std::vector<double> steadyProfile;
    std::vector<double> transientProfile;
    {
        const auto& data = datasets.front();
        std::vector<model::IdentificationSegment> steady;
        std::vector<model::IdentificationSegment> transient;
        for (std::size_t i = 0; i < data.segments.size(); ++i) {
            (i % 4 == 0 ? steady : transient).push_back(data.segments[i]);
        }
        transient.erase(std::remove_if(transient.begin(), transient.end(),
                                       [](const model::IdentificationSegment& s) {
                                           return s.label == "straight";
                                       }),
                        transient.end());
        auto config = stiffness_study::studyCalibrationConfig(
            testTrackSensors, standstillGyroBias(testTrackSensors), {});
        auto prediction = config.prediction;
        prediction.accelerometerScale = nominal.calibration.accelerometerScale;
        prediction.initialOffsets = nominal.calibration.offsets;
        const model::PredictionErrorProblem steadyProblem(nominal.vehicle, steady, prediction);
        const model::PredictionErrorProblem transientProblem(nominal.vehicle, transient, prediction);
        const auto base = nominal.calibration.coordinates;
        double steadyMin = 1e300;
        double transientMin = 1e300;
        for (int i = -12; i <= 12; ++i) {
            auto c = base;
            c.slipLevel = base.slipLevel * (1.0 + 0.025 * i);
            if (!model::coordinatesAdmissible(c)) {
                continue;
            }
            levelAxis.push_back(100.0 * 0.025 * i);
            steadyProfile.push_back(steadyProblem.evaluate(c, nominal.calibration.lidarDelay).cost);
            transientProfile.push_back(
                transientProblem.evaluate(c, nominal.calibration.lidarDelay).cost);
            steadyMin = std::min(steadyMin, steadyProfile.back());
            transientMin = std::min(transientMin, transientProfile.back());
        }
        for (auto& v : steadyProfile) {
            v -= steadyMin;
        }
        for (auto& v : transientProfile) {
            v -= transientMin;
        }
    }

    // ---- Same profile of the recommended output-error criterion (section 8.4).
    std::vector<double> directLevelAxis;
    std::vector<double> directSteadyProfile;
    std::vector<double> directTransientProfile;
    {
        const auto& data = datasets.front();
        std::vector<model::IdentificationSegment> steady;
        std::vector<model::IdentificationSegment> transient;
        for (const auto& segment : data.segments) {
            if (segment.label == "quasi-steady staircase") {
                steady.push_back(segment);
            } else if (segment.label != "straight") {
                transient.push_back(segment);
            }
        }
        const auto config = directConfigFor(testTrackSensors);
        const model::OutputErrorProblem steadyProblem(nominal.vehicle, steady, config);
        const model::OutputErrorProblem transientProblem(nominal.vehicle, transient, config);
        const auto base = nominal.direct.coordinates;
        double steadyMin = 1e300;
        double transientMin = 1e300;
        for (int i = -12; i <= 12; ++i) {
            auto c = base;
            c.slipLevel = base.slipLevel * (1.0 + 0.025 * i);
            if (!model::coordinatesAdmissible(c)) {
                continue;
            }
            const auto s = model::stiffnessFromCoordinates(loads, c);
            const auto e1 = steadyProblem.evaluate(s, nominal.direct.lidarDelay);
            const auto e2 = transientProblem.evaluate(s, nominal.direct.lidarDelay);
            if (!e1.valid || !e2.valid) {
                continue;
            }
            directLevelAxis.push_back(100.0 * 0.025 * i);
            directSteadyProfile.push_back(e1.cost);
            directTransientProfile.push_back(e2.cost);
            steadyMin = std::min(steadyMin, e1.cost);
            transientMin = std::min(transientMin, e2.cost);
        }
        for (auto& v : directSteadyProfile) {
            v -= steadyMin;
        }
        for (auto& v : directTransientProfile) {
            v -= transientMin;
        }
    }

    // ---- Regression records for the scatter figure.
    std::vector<double> steeringX;
    std::vector<double> steeringZ;
    std::vector<double> articulationX;
    std::vector<double> articulationZ;
    {
        auto gradient = model::GradientRegressionConfig{};
        gradient.yawRateBias = standstillGyroBias(testTrackSensors);
        gradient.accelerometerScale = nominal.calibration.accelerometerScale;
        gradient.accelerometerBias = nominal.calibration.accelerometerBias;
        gradient.lidarDelay = nominal.calibration.lidarDelay;
        (void)model::SteadyStateGradientEstimator::fit(
            nominal.vehicle, datasets.front().segments, gradient,
            [&](const model::RegressionRecord& r) {
                if (r.kind == model::RegressionRecord::Kind::steering) {
                    steeringX.push_back(r.x);
                    steeringZ.push_back(r.z * kToDeg);
                } else if (r.kind == model::RegressionRecord::Kind::articulation) {
                    articulationX.push_back(r.x);
                    articulationZ.push_back(r.z * kToDeg);
                }
            });
    }

    // ---- Files.
    {
        std::ofstream csv(options.outputDirectory + "/calibration.csv");
        csv << "case,method,C1f,C1r,C2r,err_C1f_pct,err_C1r_pct,err_C2r_pct,sigma_C1f_pct,"
               "sigma_C1r_pct,sigma_C2r_pct,K1_deg_per_mps2,K2_deg_per_mps2,l_deg_per_mps2,"
               "lidar_delay_s,lidar_delay_sigma_s\n";
        for (const auto& c : cases) {
            const auto sigma = sigmaOf(c.calibration.stiffnessCovariance);
            const auto row = [&](const std::string& method, const model::CorneringStiffness& s,
                                 const model::CorneringStiffness* sd, double delay, double delaySd) {
                const auto coordinates =
                    model::coordinatesFromStiffness(model::staticAxleLoads(c.vehicle), s);
                csv << '"' << c.name << "\"," << method << ',' << s.tractorFront << ','
                    << s.tractorRear << ',' << s.semitrailer << ','
                    << percent(s.tractorFront, c.truth.tractorFront) << ','
                    << percent(s.tractorRear, c.truth.tractorRear) << ','
                    << percent(s.semitrailer, c.truth.semitrailer) << ','
                    << (sd ? 100.0 * sd->tractorFront / s.tractorFront : 0.0) << ','
                    << (sd ? 100.0 * sd->tractorRear / s.tractorRear : 0.0) << ','
                    << (sd ? 100.0 * sd->semitrailer / s.semitrailer : 0.0) << ','
                    << coordinates.understeerGradient * kToDeg << ','
                    << coordinates.articulationGradient * kToDeg << ','
                    << coordinates.slipLevel * kToDeg << ',' << delay << ',' << delaySd << '\n';
            };
            row("truth", c.truth, nullptr, 0.25, 0.0);
            row("prior_A", c.calibration.prior.stiffness, nullptr, 0.0, 0.0);
            row("calibrated", c.calibration.stiffness, &sigma, c.calibration.lidarDelay,
                c.calibration.lidarDelayStd);
            const model::CorneringStiffness directSigma{
                c.direct.relativeStd[0] * c.direct.stiffness.tractorFront,
                c.direct.relativeStd[1] * c.direct.stiffness.tractorRear,
                c.direct.relativeStd[2] * c.direct.stiffness.semitrailer};
            row("direct", c.direct.stiffness, &directSigma, c.direct.lidarDelay,
                c.direct.lidarDelayStd);
        }
    }
    {
        std::ofstream csv(options.outputDirectory + "/prediction_errors.csv");
        csv << "set,method,horizon_s,lateral_rms_m,articulation_rms_deg,yaw_rate_rms_deg_s\n";
        for (std::size_t m = 0; m < methods.size(); ++m) {
            for (const auto* set : {&flatErrors, &highwayErrors}) {
                const auto& e = (*set)[m];
                for (std::size_t k = 0; k < e.time.size(); k += 5) {
                    csv << (set == &flatErrors ? "track" : "highway") << ',' << methods[m].label
                        << ',' << e.time[k] << ',' << e.lateral[k] << ','
                        << e.articulation[k] * kToDeg << ',' << e.yawRate[k] * kToDeg << '\n';
                }
            }
        }
    }
    {
        std::ofstream csv(options.outputDirectory + "/cost_profile.csv");
        csv << "slip_level_change_pct,delta_J_quasi_steady,delta_J_transient\n";
        for (std::size_t i = 0; i < levelAxis.size(); ++i) {
            csv << levelAxis[i] << ',' << steadyProfile[i] << ',' << transientProfile[i] << '\n';
        }
    }
    {
        std::ofstream csv(options.outputDirectory + "/cost_profile_direct.csv");
        csv << "slip_level_change_pct,delta_J_quasi_steady,delta_J_transient\n";
        for (std::size_t i = 0; i < directLevelAxis.size(); ++i) {
            csv << directLevelAxis[i] << ',' << directSteadyProfile[i] << ','
                << directTransientProfile[i] << '\n';
        }
    }
    {
        std::ofstream csv(options.outputDirectory + "/online.csv");
        csv << "start,time_s,err_C1f_pct,err_C1r_pct,err_C2r_pct,K1_deg,K2_deg\n";
        for (const auto* trace : onlineTraces) {
            for (std::size_t i = 0; i < trace->time.size(); ++i) {
                csv << '"' << trace->label << "\"," << trace->time[i] << ',' << trace->front[i]
                    << ',' << trace->rear[i] << ',' << trace->semitrailer[i] << ','
                    << trace->understeer[i] << ',' << trace->articulation[i] << '\n';
            }
        }
    }
    {
        std::ofstream csv(options.outputDirectory + "/online_switching.csv");
        csv << "time_s,err_C1f_pct,err_C1r_pct,err_C2r_pct\n";
        for (std::size_t i = 0; i < switching.time.size(); ++i) {
            csv << switching.time[i] << ',' << switching.front[i] << ',' << switching.rear[i] << ',';
            if (std::isfinite(switching.semitrailer[i])) {
                csv << switching.semitrailer[i];
            }
            csv << '\n';
        }
    }

    // ---- Figures.
    const std::string figures = options.figuresDirectory + "/";
    {
        stiffness_study::PlotSpec spec;
        spec.title = "Scheme B: quasi-steady records (nominal 18 t, lidar 0.5 deg)";
        spec.xLabel = "corrected lateral acceleration a_y [m/s^2]";
        spec.yLabel = "left-hand side of (S10)/(S11) [deg]";
        spec.series.push_back({"delta - L1 r1/U", steeringX, steeringZ, "#1f77b4", false, true});
        spec.series.push_back(
            {"phi - (L2-lh) r1/U", articulationX, articulationZ, "#ff7f0e", false, true});
        const auto& g = nominal.calibration.gradients;
        for (const auto* fit : {&g.steering, &g.articulation}) {
            stiffness_study::PlotSeries line;
            line.label = fit == &g.steering ? "fit: K1" : "fit: K2";
            line.color = fit == &g.steering ? "#0b3d6b" : "#a14d00";
            for (const double a : {-2.2, 2.2}) {
                line.x.push_back(a);
                line.y.push_back((fit->offset + fit->gradient * a) * kToDeg);
            }
            spec.series.push_back(line);
        }
        stiffness_study::writeSvgPlot(figures + "stiffness_steady_state_fit.svg", spec);
    }
    {
        stiffness_study::PlotSpec spec;
        spec.title = "Output-error cost along the slip level l (K1, K2 fixed)";
        spec.xLabel = "l relative to the calibrated value [%]";
        spec.yLabel = "J - min J";
        spec.series.push_back(
            {"quasi-steady staircases only", directLevelAxis, directSteadyProfile, "#d62728"});
        spec.series.push_back(
            {"sine + pseudo-random runs only", directLevelAxis, directTransientProfile, "#1f77b4"});
        stiffness_study::writeSvgPlot(figures + "stiffness_cost_profile.svg", spec);
    }
    {
        stiffness_study::PlotSpec spec;
        spec.title = "Direct swarm: best output-error cost (nominal 18 t, lidar 0.5 deg)";
        spec.xLabel = "iteration";
        spec.yLabel = "best J - final best J";
        stiffness_study::PlotSeries s;
        s.label = "PSO on ln C1f, ln C1r, ln C2r, tau";
        const auto& history = nominal.direct.swarmHistory;
        for (std::size_t i = 0; i < history.size(); ++i) {
            s.x.push_back(static_cast<double>(i + 1));
            s.y.push_back(history[i] - history.back());
        }
        spec.series.push_back(s);
        stiffness_study::writeSvgPlot(figures + "stiffness_pso_convergence.svg", spec);
    }
    {
        stiffness_study::PlotSpec spec;
        spec.title = "2 s open-loop prediction, track validation (nominal 18 t)";
        spec.xLabel = "prediction horizon [s]";
        spec.yLabel = "RMS lateral error of the tractor CG [m]";
        for (std::size_t m = 0; m < methods.size(); ++m) {
            if (!methods[m].plotted) {
                continue;
            }
            spec.series.push_back({methods[m].label, flatErrors[m].time, flatErrors[m].lateral,
                                   methods[m].color, methods[m].dashed});
        }
        stiffness_study::writeSvgPlot(figures + "stiffness_prediction_lateral.svg", spec);
        spec.title = "2 s open-loop prediction, track validation (nominal 18 t)";
        spec.yLabel = "RMS articulation error [deg]";
        spec.series.clear();
        for (std::size_t m = 0; m < methods.size(); ++m) {
            if (!methods[m].plotted) {
                continue;
            }
            std::vector<double> deg;
            for (const double v : flatErrors[m].articulation) {
                deg.push_back(v * kToDeg);
            }
            spec.series.push_back(
                {methods[m].label, flatErrors[m].time, deg, methods[m].color, methods[m].dashed});
        }
        stiffness_study::writeSvgPlot(figures + "stiffness_prediction_articulation.svg", spec);
    }
    {
        stiffness_study::PlotSpec spec;
        spec.title = "Online adapter, heavy 30 t semitrailer on a highway drive";
        spec.xLabel = "time [s]";
        spec.yLabel = "published stiffness error vs truth [%]";
        spec.series.push_back({"C1f, from 18 t direct calib.", fromNominal.time, fromNominal.front, "#1f77b4"});
        spec.series.push_back({"C1r, from 18 t direct calib.", fromNominal.time, fromNominal.rear, "#ff7f0e"});
        spec.series.push_back({"C2r, from 18 t direct calib.", fromNominal.time, fromNominal.semitrailer, "#2ca02c"});
        spec.series.push_back({"C1f, from prior A", fromPrior.time, fromPrior.front, "#1f77b4", true});
        spec.series.push_back({"C1r, from prior A", fromPrior.time, fromPrior.rear, "#ff7f0e", true});
        spec.series.push_back({"C2r, from prior A", fromPrior.time, fromPrior.semitrailer, "#2ca02c", true});
        stiffness_study::writeSvgPlot(figures + "stiffness_online_adaptation.svg", spec);
    }
    {
        stiffness_study::PlotSpec spec;
        spec.title = "Online identifier: alone | 18 t | alone | 30 t, from the tyre-data prior";
        spec.xLabel = "time [s]";
        spec.yLabel = "published stiffness error vs truth [%]";
        spec.series.push_back({"C1f", switching.time, switching.front, "#1f77b4"});
        spec.series.push_back({"C1r", switching.time, switching.rear, "#ff7f0e"});
        // C2r exists only while coupled: one line per coupled phase.
        for (std::size_t p = 0; p < switching.phases.size(); ++p) {
            if (!switching.phases[p].coupled) {
                continue;
            }
            stiffness_study::PlotSeries series;
            series.label = "C2r, " + switching.phases[p].name;
            series.color = "#2ca02c";
            series.dashed = series.label.find("30 t") != std::string::npos;
            const double end = p + 1 < switching.phases.size() ? switching.phases[p + 1].start
                                                                : 1.0e300;
            for (std::size_t i = 0; i < switching.time.size(); ++i) {
                if (switching.time[i] >= switching.phases[p].start && switching.time[i] < end &&
                    std::isfinite(switching.semitrailer[i])) {
                    series.x.push_back(switching.time[i]);
                    series.y.push_back(switching.semitrailer[i]);
                }
            }
            spec.series.push_back(series);
        }
        spec.yMinimum = -30.0;
        spec.yMaximum = 30.0;
        stiffness_study::writeSvgPlot(figures + "stiffness_online_switching.svg", spec);
    }

    // ---- Summary.
    std::ostringstream md;
    md << "# Cornering-stiffness study summary\n\n";
    md << "Truth simulator: exact planar two-body model, nonlinear load-sensitive tyres, relaxation,"
          " load transfer, steering compliance, three-axle semitrailer, rolling resistance.\n"
          "Test track: 50 Hz logging, speeds 10/15/20 m/s, staircase + sine + pseudo-random +"
          " straight per speed; lidar 10 Hz with 100-400 ms uniform delay, arrival time only.\n\n";
    md << "## Direct calibration (recommended)\n\n";
    md << "| case | axle | truth [kN/rad] | direct | error | 1 sigma (Gauss-Newton) |\n"
          "|---|---|---|---|---|---|\n";
    for (const auto& c : cases) {
        const char* axles[3] = {"C1f", "C1r", "C2r"};
        const double truthValues[3] = {c.truth.tractorFront, c.truth.tractorRear, c.truth.semitrailer};
        const double estimate[3] = {c.direct.stiffness.tractorFront, c.direct.stiffness.tractorRear,
                                    c.direct.stiffness.semitrailer};
        for (int i = 0; i < 3; ++i) {
            md << "| " << c.name << " | " << axles[i] << " | " << kn(truthValues[i]) << " | "
               << kn(estimate[i]) << " | " << signedFixed(percent(estimate[i], truthValues[i]), 2)
               << " % | " << fixed(100.0 * c.direct.relativeStd[i], 2) << " % |\n";
        }
    }
    md << "\n| case | K1 / K2 / l est [deg/(m/s^2)] | lidar delay [s] | accel. scale / bias | delta0 est / true"
          " [deg] | b_r est / true [deg/s] | phi0 est / true [deg] | normalized residual r / phi / a |"
          " evaluations | swarm iters | wall [s] |\n|---|---|---|---|---|---|---|---|---|---|---|\n";
    for (const auto& c : cases) {
        const auto& r = c.direct;
        md << "| " << c.name << " | " << fixed(r.coordinates.understeerGradient * kToDeg, 3) << " / "
           << fixed(r.coordinates.articulationGradient * kToDeg, 3) << " / "
           << fixed(r.coordinates.slipLevel * kToDeg, 3) << " | " << fixed(r.lidarDelay, 3) << " +- "
           << fixed(r.lidarDelayStd, 3) << " | " << fixed(r.accelerometerScale, 4) << " / "
           << fixed(r.accelerometerBias, 3) << " | " << fixed(r.offsets.steering * kToDeg, 3) << " / "
           << fixed(c.sensors.steeringOffset * kToDeg, 3) << " | "
           << fixed(r.offsets.yawRate * kToDeg, 3) << " / " << fixed(c.sensors.yawRateBias * kToDeg, 3)
           << " | " << fixed(r.offsets.lidar * kToDeg, 3) << " / "
           << fixed(c.sensors.lidarOffset * kToDeg, 3) << " | " << fixed(r.normalizedResidual[0], 2)
           << " / " << fixed(r.normalizedResidual[1], 2) << " / " << fixed(r.normalizedResidual[2], 2)
           << " | " << r.evaluations << " | " << r.iterations << " | " << fixed(c.directSeconds, 1)
           << " |\n";
    }
    {
        const auto& c = cases.front();
        md << "\nDirect calibration of the same nominal campaign with the single-axle (K27) model:\n\n";
        md << "| axle | truth [kN/rad] | single-axle estimate | error |\n|---|---|---|---|\n";
        const char* axles[3] = {"C1f", "C1r", "C2r"};
        const double truthValues[3] = {c.truth.tractorFront, c.truth.tractorRear, c.truth.semitrailer};
        const double estimate[3] = {singleAxleDirect.stiffness.tractorFront,
                                    singleAxleDirect.stiffness.tractorRear,
                                    singleAxleDirect.stiffness.semitrailer};
        for (int i = 0; i < 3; ++i) {
            md << "| " << axles[i] << " | " << kn(truthValues[i]) << " | " << kn(estimate[i]) << " | "
               << signedFixed(percent(estimate[i], truthValues[i]), 2) << " % |\n";
        }
        md << "\nNormalized residual r / phi / a: correct model "
           << fixed(c.direct.normalizedResidual[0], 2) << " / "
           << fixed(c.direct.normalizedResidual[1], 2) << " / "
           << fixed(c.direct.normalizedResidual[2], 2) << ", single-axle model "
           << fixed(singleAxleDirect.normalizedResidual[0], 2) << " / "
           << fixed(singleAxleDirect.normalizedResidual[1], 2) << " / "
           << fixed(singleAxleDirect.normalizedResidual[2], 2) << ".\n";
    }
    md << "\nOutput-error cost along l (K1, K2 fixed at the direct estimate), J - min J:\n\n"
          "| l change [%] | quasi-steady staircases | sine + pseudo-random |\n|---|---|---|\n";
    for (std::size_t i = 0; i < directLevelAxis.size(); ++i) {
        const double level = directLevelAxis[i];
        const double magnitude = std::abs(level);
        if (magnitude == 20.0 || magnitude == 10.0 || magnitude == 5.0 || magnitude == 2.5 ||
            magnitude == 0.0) {
            md << "| " << signedFixed(level, 1) << " | " << fixed(directSteadyProfile[i], 0) << " | "
               << fixed(directTransientProfile[i], 0) << " |\n";
        }
    }
    md << "\n## High-accuracy pipeline (A+B+C+D+E)\n\n";
    md << "| case | axle | truth [kN/rad] | prior A | stage D | error D | 1 sigma D | final D+E |"
          " error | 1 sigma |\n";
    md << "|---|---|---|---|---|---|---|---|---|---|\n";
    for (const auto& c : cases) {
        const auto sigma = sigmaOf(c.calibration.stiffnessCovariance);
        const auto loads = model::staticAxleLoads(c.vehicle);
        const auto stageD =
            model::stiffnessFromCoordinates(loads, c.calibration.predictionErrorCoordinates);
        const auto sigmaD = stiffnessSigma(loads, c.calibration.predictionErrorCoordinates,
                                           c.calibration.predictionErrorCovariance);
        const double sdD[3] = {sigmaD.tractorFront, sigmaD.tractorRear, sigmaD.semitrailer};
        const char* axles[3] = {"C1f", "C1r", "C2r"};
        const double truthValues[3] = {c.truth.tractorFront, c.truth.tractorRear, c.truth.semitrailer};
        const double prior[3] = {c.calibration.prior.stiffness.tractorFront,
                                 c.calibration.prior.stiffness.tractorRear,
                                 c.calibration.prior.stiffness.semitrailer};
        const double d[3] = {stageD.tractorFront, stageD.tractorRear, stageD.semitrailer};
        const double estimate[3] = {c.calibration.stiffness.tractorFront,
                                    c.calibration.stiffness.tractorRear,
                                    c.calibration.stiffness.semitrailer};
        const double sd[3] = {sigma.tractorFront, sigma.tractorRear, sigma.semitrailer};
        for (int i = 0; i < 3; ++i) {
            md << "| " << c.name << " | " << axles[i] << " | " << kn(truthValues[i]) << " | "
               << kn(prior[i]) << " (" << signedFixed(percent(prior[i], truthValues[i]), 1)
               << " %) | " << kn(d[i]) << " | " << signedFixed(percent(d[i], truthValues[i]), 2)
               << " % | " << fixed(100.0 * sdD[i] / d[i], 2) << " % | " << kn(estimate[i]) << " | "
               << signedFixed(percent(estimate[i], truthValues[i]), 2) << " % | "
               << fixed(100.0 * sd[i] / estimate[i], 2) << " % |\n";
        }
    }
    md << "\n| case | K1 truth / est [deg/(m/s^2)] | K2 truth / est | l truth / est | lidar delay est"
          " [s] | accel. scale | swarm evals | scoring iters D / E | data [s] | wall [s] |\n";
    md << "|---|---|---|---|---|---|---|---|---|---|\n";
    for (const auto& c : cases) {
        const auto& r = c.calibration;
        md << "| " << c.name << " | " << fixed(c.truthCoordinates.understeerGradient * kToDeg, 3)
           << " / " << fixed(r.coordinates.understeerGradient * kToDeg, 3) << " | "
           << fixed(c.truthCoordinates.articulationGradient * kToDeg, 3) << " / "
           << fixed(r.coordinates.articulationGradient * kToDeg, 3) << " | "
           << fixed(c.truthCoordinates.slipLevel * kToDeg, 3) << " / "
           << fixed(r.coordinates.slipLevel * kToDeg, 3) << " | " << fixed(r.lidarDelay, 3)
           << " +- " << fixed(r.lidarDelayStd, 3) << " | " << fixed(r.accelerometerScale, 4) << " | "
           << r.swarmEvaluations << " | " << r.iterations << " / " << r.multiStepIterations
           << " | " << fixed(c.dataSeconds, 0) << " | " << fixed(c.seconds, 1) << " |\n";
    }
    {
        const auto& c = cases.front();
        const auto sigma = sigmaOf(singleAxle.stiffnessCovariance);
        md << "\nSame nominal 0.5 deg campaign identified with the single-axle (K27) model, i.e."
              " without the semitrailer group term (" << fixed(singleAxleSeconds, 1) << " s):\n\n";
        md << "| axle | truth [kN/rad] | stage D | error D | 1 sigma D | final D+E | error |"
              " 1 sigma |\n|---|---|---|---|---|---|---|---|\n";
        const auto loads = model::staticAxleLoads(c.vehicle);
        const auto stageD =
            model::stiffnessFromCoordinates(loads, singleAxle.predictionErrorCoordinates);
        const auto sigmaD = stiffnessSigma(loads, singleAxle.predictionErrorCoordinates,
                                           singleAxle.predictionErrorCovariance);
        const char* axles[3] = {"C1f", "C1r", "C2r"};
        const double truthValues[3] = {c.truth.tractorFront, c.truth.tractorRear, c.truth.semitrailer};
        const double d[3] = {stageD.tractorFront, stageD.tractorRear, stageD.semitrailer};
        const double sdD[3] = {sigmaD.tractorFront, sigmaD.tractorRear, sigmaD.semitrailer};
        const double estimate[3] = {singleAxle.stiffness.tractorFront, singleAxle.stiffness.tractorRear,
                                    singleAxle.stiffness.semitrailer};
        const double sd[3] = {sigma.tractorFront, sigma.tractorRear, sigma.semitrailer};
        for (int i = 0; i < 3; ++i) {
            md << "| " << axles[i] << " | " << kn(truthValues[i]) << " | " << kn(d[i]) << " | "
               << signedFixed(percent(d[i], truthValues[i]), 2) << " % | "
               << fixed(100.0 * sdD[i] / d[i], 2) << " % | " << kn(estimate[i]) << " | "
               << signedFixed(percent(estimate[i], truthValues[i]), 2) << " % | "
               << fixed(100.0 * sd[i] / estimate[i], 2) << " % |\n";
        }
    }
    md << "\nInformation eigenvalues of the data term in prior-scaled coordinates (nominal 0.5 deg),"
          " ascending, with the weakest direction (K1, K2, l, tau):\n\n";
    {
        const auto& r = nominal.calibration;
        md << "- eigenvalues:";
        for (const double v : r.informationEigenvalues) {
            md << ' ' << std::scientific << std::setprecision(3) << v;
        }
        md << std::defaultfloat << "\n- weakest direction:";
        for (std::size_t i = 0; i < r.informationEigenvectors.rows(); ++i) {
            md << ' ' << fixed(r.informationEigenvectors(i, 0), 3);
        }
        md << "\n\n";
    }
    md << "## 2 s open-loop prediction (nominal 18 t)\n\n";
    md << "| parameters | C1f / C1r / C2r [kN/rad] | track: lateral RMS at 2 s [m] | track: phi RMS"
          " at 2 s [deg] | highway: lateral RMS at 2 s [m] | highway: phi RMS at 2 s [deg] |\n";
    md << "|---|---|---|---|---|---|\n";
    for (std::size_t m = 0; m < methods.size(); ++m) {
        const auto& s = methods[m].stiffness;
        md << "| " << methods[m].label << " | " << kn(s.tractorFront) << " / " << kn(s.tractorRear)
           << " / " << kn(s.semitrailer) << " | " << fixed(flatErrors[m].lateral.back(), 3) << " | "
           << fixed(flatErrors[m].articulation.back() * kToDeg, 3) << " | "
           << fixed(highwayErrors[m].lateral.back(), 3) << " | "
           << fixed(highwayErrors[m].articulation.back() * kToDeg, 3) << " |\n";
    }
    md << "\n## Online adapter (heavy 30 t, 20 Hz production sensors, "
       << fixed(onlineDuration, 0) << " s highway drive)\n\n";
    md << "| start | publications | window solves / accepted | final C1f err | final C1r err | final"
          " C2r err | final 2 s lat [m] | final 2 s phi [deg] |\n|---|---|---|---|---|---|---|---|\n";
    for (std::size_t t = 0; t < onlineTraces.size(); ++t) {
        const auto* trace = onlineTraces[t];
        md << "| " << trace->label << " | " << trace->publications << " | " << trace->windowSolves
           << " / " << trace->windowAccepted << " | " << signedFixed(trace->front.back(), 2)
           << " % | " << signedFixed(trace->rear.back(), 2) << " % | "
           << signedFixed(trace->semitrailer.back(), 2) << " % | "
           << fixed(onlinePredictions[t].lateral.back(), 3) << " | "
           << fixed(onlinePredictions[t].articulation.back() * kToDeg, 3) << " |\n";
    }
    md << "\nTruth stiffnesses on the same held-out runs: " << fixed(onlineFloor.lateral.back(), 3)
       << " m, " << fixed(onlineFloor.articulation.back() * kToDeg, 3) << " deg.\n";
    md << "\n## Truth against coupling state and payload\n\n";
    md << "| state | W1f / W1r / W2r [kN] | C1f / C1r / C2r [kN/rad] | K1 [deg/(m/s^2)] |"
          " K2 [deg/(m/s^2)] |\n|---|---|---|---|---|\n";
    for (const auto& row : configurationRows) {
        md << "| " << row.name << " | " << fixed(row.loads.tractorFront / 1000.0, 1) << " / "
           << fixed(row.loads.tractorRear / 1000.0, 1) << " / "
           << (row.coupled ? fixed(row.loads.semitrailer / 1000.0, 1) : std::string("-")) << " | "
           << kn(row.stiffness.tractorFront) << " / " << kn(row.stiffness.tractorRear) << " / "
           << (row.coupled ? kn(row.stiffness.semitrailer) : std::string("-")) << " | "
           << fixed(row.understeer, 3) << " | "
           << (row.coupled ? fixed(row.articulation, 3) : std::string("-")) << " |\n";
    }
    md << "\n18 t stiffness reused for the tractor alone: K1 " << fixed(reusedUndersteer, 3)
       << " (truth " << fixed(configurationRows.front().understeer, 3)
       << "), steady lateral-acceleration gain " << signedFixed(reusedGainError[0], 1) << " % / "
       << signedFixed(reusedGainError[1], 1) << " % at 15 / 20 m/s. Fifth wheel 0.4 m ahead of the"
       << " drive axle: C1f at 30 t is " << signedFixed(fifthWheelFrontChange, 1)
       << " % against the tractor alone.\n";
    md << "\n## Mis-stated semitrailer parameters (heavy 30 t campaign, direct scheme)\n\n";
    md << "| stated | C1f / C1r / C2r err [%] | re-identified: 2 s lat [m] / phi [deg] |"
          " true stiffness kept: 2 s lat [m] / phi [deg] |\n|---|---|---|---|\n";
    for (const auto& m : misstated) {
        md << "| " << m.label << " | "
           << signedFixed(percent(m.result.stiffness.tractorFront, heavy.truth.tractorFront), 1) << " / "
           << signedFixed(percent(m.result.stiffness.tractorRear, heavy.truth.tractorRear), 1) << " / "
           << signedFixed(percent(m.result.stiffness.semitrailer, heavy.truth.semitrailer), 1) << " | "
           << fixed(m.identified.lateral.back(), 3) << " / "
           << fixed(m.identified.articulation.back() * kToDeg, 3) << " | "
           << fixed(m.unchanged.lateral.back(), 3) << " / "
           << fixed(m.unchanged.articulation.back() * kToDeg, 3) << " |\n";
    }
    md << "\n## Online identifier across coupling changes (tyre-data prior, no offline"
          " calibration, 20 Hz)\n\n";
    md << "| phase | m2 applied [kg] | 60 s: C1f / C1r / C2r err [%] | 60 s: 2 s lat [m] / phi [deg] |"
          " end: C1f / C1r / C2r err [%] | end: 2 s lat [m] / phi [deg] | floor lat / phi |"
          " windows accepted / solved | payload changes |\n"
          "|---|---|---|---|---|---|---|---|---|\n";
    const auto errors = [](const stiffness_study::SwitchingPoint& p, bool coupled) {
        return signedFixed(p.error[0], 1) + " / " + signedFixed(p.error[1], 1) + " / " +
               (coupled ? signedFixed(p.error[2], 1) : std::string("-"));
    };
    for (const auto& phase : switching.phases) {
        md << "| " << phase.name << " | " << fixed(phase.appliedMass, 0) << " | "
           << errors(phase.early, phase.coupled) << " | " << fixed(phase.early.lateral, 3) << " / "
           << fixed(phase.early.articulation, 3) << " | " << errors(phase.end, phase.coupled)
           << " | " << fixed(phase.end.lateral, 3) << " / " << fixed(phase.end.articulation, 3)
           << " | " << fixed(phase.floorLateral, 3) << " / " << fixed(phase.floorArticulation, 3)
           << " | " << phase.windowAccepted << " / " << phase.windowSolves << " | "
           << phase.payloadChanges << " |\n";
    }
    const auto& control = switching.lastPhaseExactMass;
    md << "\nControl, last phase alone from the prior with its exact mass: end "
       << errors(control, switching.phases.back().coupled) << " %, 2 s "
       << fixed(control.lateral, 3) << " m / " << fixed(control.articulation, 3) << " deg.\n";
    const double total =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    md << "\nTotal wall time: " << fixed(total, 1) << " s\n";
    {
        std::ofstream file(options.outputDirectory + "/summary.md");
        file << md.str();
    }
    std::cout << '\n' << md.str();
    return 0;
}
