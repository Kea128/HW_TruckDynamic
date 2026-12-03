#pragma once

#include <limits>
#include <string>
#include <vector>

// Minimal dependency-free SVG line/scatter plot for the study figures.
namespace stiffness_study {

struct PlotSeries {
    std::string label;
    std::vector<double> x;
    std::vector<double> y;
    std::string color{"#1f77b4"};
    bool dashed{false};
    bool markers{false};  // draw points instead of a polyline
};

struct PlotSpec {
    std::string title;
    std::string xLabel;
    std::string yLabel;
    std::vector<PlotSeries> series;
    int width{820};
    int height{440};
    // Leave NaN for automatic limits.
    double yMinimum{std::numeric_limits<double>::quiet_NaN()};
    double yMaximum{std::numeric_limits<double>::quiet_NaN()};
};

// Throws std::runtime_error when the file cannot be written.
void writeSvgPlot(const std::string& path, const PlotSpec& spec);

// Grouped vertical bars, one group per category. Bars above yMaximum are
// clipped and carry their value as text.
struct BarSeries {
    std::string label;
    std::vector<double> values;  // one per category
    std::string color{"#1f77b4"};
};

struct BarSpec {
    std::string title;
    std::string yLabel;
    std::vector<std::string> categories;
    std::vector<BarSeries> series;
    int width{980};
    int height{470};
    double yMaximum{std::numeric_limits<double>::quiet_NaN()};
};

void writeSvgBars(const std::string& path, const BarSpec& spec);

}  // namespace stiffness_study
