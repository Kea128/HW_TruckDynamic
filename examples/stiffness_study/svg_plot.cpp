#include "svg_plot.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace stiffness_study {
namespace {

// 1-2-5 tick spacing giving about `target` intervals.
double niceStep(double span, int target) {
    const double raw = span / std::max(target, 1);
    const double magnitude = std::pow(10.0, std::floor(std::log10(raw)));
    const double normalized = raw / magnitude;
    const double nice = normalized < 1.5 ? 1.0 : normalized < 3.5 ? 2.0 : normalized < 7.5 ? 5.0 : 10.0;
    return nice * magnitude;
}

std::string escape(const std::string& text) {
    std::string out;
    for (const char c : text) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            default: out += c;
        }
    }
    return out;
}

std::string format(double value, double step) {
    std::ostringstream text;
    const int decimals = step >= 1.0 ? 0 : static_cast<int>(std::ceil(-std::log10(step) - 1e-9));
    text << std::fixed << std::setprecision(std::clamp(decimals, 0, 6)) << value;
    return text.str();
}

}  // namespace

void writeSvgPlot(const std::string& path, const PlotSpec& spec) {
    double xMin = std::numeric_limits<double>::infinity();
    double xMax = -xMin;
    double yMin = xMin;
    double yMax = -xMin;
    for (const auto& s : spec.series) {
        for (std::size_t i = 0; i < std::min(s.x.size(), s.y.size()); ++i) {
            if (!std::isfinite(s.x[i]) || !std::isfinite(s.y[i])) {
                continue;
            }
            xMin = std::min(xMin, s.x[i]);
            xMax = std::max(xMax, s.x[i]);
            yMin = std::min(yMin, s.y[i]);
            yMax = std::max(yMax, s.y[i]);
        }
    }
    if (!std::isfinite(xMin)) {
        xMin = 0.0;
        xMax = 1.0;
        yMin = 0.0;
        yMax = 1.0;
    }
    if (std::isfinite(spec.yMinimum)) {
        yMin = spec.yMinimum;
    }
    if (std::isfinite(spec.yMaximum)) {
        yMax = spec.yMaximum;
    }
    if (xMax - xMin < 1e-12) {
        xMax = xMin + 1.0;
    }
    if (yMax - yMin < 1e-12) {
        yMax = yMin + 1.0;
    }
    const double yPad = 0.05 * (yMax - yMin);
    if (!std::isfinite(spec.yMinimum)) {
        yMin -= yPad;
    }
    if (!std::isfinite(spec.yMaximum)) {
        yMax += yPad;
    }

    const double left = 78.0;
    const double right = 190.0;
    const double top = 40.0;
    const double bottom = 58.0;
    const double plotWidth = spec.width - left - right;
    const double plotHeight = spec.height - top - bottom;
    const auto px = [&](double x) { return left + (x - xMin) / (xMax - xMin) * plotWidth; };
    const auto py = [&](double y) { return top + (yMax - y) / (yMax - yMin) * plotHeight; };

    std::ofstream out(path);
    if (!out) {
        throw std::runtime_error("cannot write " + path);
    }
    out << std::fixed << std::setprecision(2);
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << spec.width << "\" height=\""
        << spec.height << "\" font-family=\"Segoe UI, Microsoft YaHei, sans-serif\" font-size=\"12\">\n";
    out << "<rect width=\"100%\" height=\"100%\" fill=\"white\"/>\n";
    out << "<text x=\"" << left << "\" y=\"24\" font-size=\"15\" font-weight=\"bold\">"
        << escape(spec.title) << "</text>\n";

    const double xStep = niceStep(xMax - xMin, 8);
    const double yStep = niceStep(yMax - yMin, 6);
    for (double x = std::ceil(xMin / xStep) * xStep; x <= xMax + 1e-9 * xStep; x += xStep) {
        out << "<line x1=\"" << px(x) << "\" y1=\"" << top << "\" x2=\"" << px(x) << "\" y2=\""
            << top + plotHeight << "\" stroke=\"#e6e6e6\"/>\n";
        out << "<text x=\"" << px(x) << "\" y=\"" << top + plotHeight + 18
            << "\" text-anchor=\"middle\">" << format(x, xStep) << "</text>\n";
    }
    for (double y = std::ceil(yMin / yStep) * yStep; y <= yMax + 1e-9 * yStep; y += yStep) {
        out << "<line x1=\"" << left << "\" y1=\"" << py(y) << "\" x2=\"" << left + plotWidth
            << "\" y2=\"" << py(y) << "\" stroke=\"#e6e6e6\"/>\n";
        out << "<text x=\"" << left - 8 << "\" y=\"" << py(y) + 4 << "\" text-anchor=\"end\">"
            << format(y, yStep) << "</text>\n";
    }
    out << "<rect x=\"" << left << "\" y=\"" << top << "\" width=\"" << plotWidth << "\" height=\""
        << plotHeight << "\" fill=\"none\" stroke=\"#444\"/>\n";
    out << "<text x=\"" << left + plotWidth / 2 << "\" y=\"" << spec.height - 14
        << "\" text-anchor=\"middle\">" << escape(spec.xLabel) << "</text>\n";
    out << "<text transform=\"translate(18," << top + plotHeight / 2
        << ") rotate(-90)\" text-anchor=\"middle\">" << escape(spec.yLabel) << "</text>\n";

    out << "<clipPath id=\"plot\"><rect x=\"" << left << "\" y=\"" << top << "\" width=\""
        << plotWidth << "\" height=\"" << plotHeight << "\"/></clipPath>\n";
    out << "<g clip-path=\"url(#plot)\">\n";
    for (const auto& s : spec.series) {
        const std::size_t count = std::min(s.x.size(), s.y.size());
        if (s.markers) {
            for (std::size_t i = 0; i < count; ++i) {
                if (std::isfinite(s.x[i]) && std::isfinite(s.y[i])) {
                    out << "<circle cx=\"" << px(s.x[i]) << "\" cy=\"" << py(s.y[i])
                        << "\" r=\"2.2\" fill=\"" << s.color << "\" fill-opacity=\"0.55\"/>\n";
                }
            }
            continue;
        }
        out << "<polyline fill=\"none\" stroke=\"" << s.color << "\" stroke-width=\"1.8\"";
        if (s.dashed) {
            out << " stroke-dasharray=\"6 4\"";
        }
        out << " points=\"";
        for (std::size_t i = 0; i < count; ++i) {
            if (std::isfinite(s.x[i]) && std::isfinite(s.y[i])) {
                out << px(s.x[i]) << ',' << py(s.y[i]) << ' ';
            }
        }
        out << "\"/>\n";
    }
    out << "</g>\n";

    double legendY = top + 10;
    for (const auto& s : spec.series) {
        const double lx = left + plotWidth + 14;
        if (s.markers) {
            out << "<circle cx=\"" << lx + 10 << "\" cy=\"" << legendY << "\" r=\"3\" fill=\""
                << s.color << "\"/>\n";
        } else {
            out << "<line x1=\"" << lx << "\" y1=\"" << legendY << "\" x2=\"" << lx + 22
                << "\" y2=\"" << legendY << "\" stroke=\"" << s.color << "\" stroke-width=\"2\"";
            if (s.dashed) {
                out << " stroke-dasharray=\"6 4\"";
            }
            out << "/>\n";
        }
        out << "<text x=\"" << lx + 28 << "\" y=\"" << legendY + 4 << "\">" << escape(s.label)
            << "</text>\n";
        legendY += 20;
    }
    out << "</svg>\n";
}

void writeSvgBars(const std::string& path, const BarSpec& spec) {
    double yMax = 0.0;
    for (const auto& s : spec.series) {
        for (const double v : s.values) {
            if (std::isfinite(v)) {
                yMax = std::max(yMax, v);
            }
        }
    }
    if (std::isfinite(spec.yMaximum)) {
        yMax = spec.yMaximum;
    }
    if (!(yMax > 0.0)) {
        yMax = 1.0;
    }
    const double left = 70.0;
    const double right = 170.0;
    const double top = 40.0;
    const double bottom = 120.0;
    const double plotWidth = spec.width - left - right;
    const double plotHeight = spec.height - top - bottom;
    const auto py = [&](double y) { return top + (yMax - y) / yMax * plotHeight; };
    const std::size_t groups = std::max<std::size_t>(spec.categories.size(), 1);
    const double groupWidth = plotWidth / static_cast<double>(groups);
    const double barWidth =
        0.8 * groupWidth / static_cast<double>(std::max<std::size_t>(spec.series.size(), 1));

    std::ofstream out(path);
    if (!out) {
        throw std::runtime_error("cannot write " + path);
    }
    out << std::fixed << std::setprecision(2);
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << spec.width << "\" height=\""
        << spec.height << "\" font-family=\"Segoe UI, Microsoft YaHei, sans-serif\" font-size=\"12\">\n";
    out << "<rect width=\"100%\" height=\"100%\" fill=\"white\"/>\n";
    out << "<text x=\"" << left << "\" y=\"24\" font-size=\"15\" font-weight=\"bold\">"
        << escape(spec.title) << "</text>\n";
    const double yStep = niceStep(yMax, 6);
    for (double y = 0.0; y <= yMax + 1e-9 * yStep; y += yStep) {
        out << "<line x1=\"" << left << "\" y1=\"" << py(y) << "\" x2=\"" << left + plotWidth
            << "\" y2=\"" << py(y) << "\" stroke=\"#e6e6e6\"/>\n";
        out << "<text x=\"" << left - 8 << "\" y=\"" << py(y) + 4 << "\" text-anchor=\"end\">"
            << format(y, yStep) << "</text>\n";
    }
    out << "<rect x=\"" << left << "\" y=\"" << top << "\" width=\"" << plotWidth << "\" height=\""
        << plotHeight << "\" fill=\"none\" stroke=\"#444\"/>\n";
    out << "<text transform=\"translate(18," << top + plotHeight / 2
        << ") rotate(-90)\" text-anchor=\"middle\">" << escape(spec.yLabel) << "</text>\n";
    for (std::size_t g = 0; g < spec.categories.size(); ++g) {
        const double gx = left + groupWidth * static_cast<double>(g) + 0.1 * groupWidth;
        for (std::size_t s = 0; s < spec.series.size(); ++s) {
            const auto& series = spec.series[s];
            if (g >= series.values.size() || !std::isfinite(series.values[g])) {
                continue;
            }
            const double value = series.values[g];
            const double shown = std::clamp(value, 0.0, yMax);
            const double x = gx + barWidth * static_cast<double>(s);
            out << "<rect x=\"" << x << "\" y=\"" << py(shown) << "\" width=\"" << barWidth * 0.92
                << "\" height=\"" << py(0.0) - py(shown) << "\" fill=\"" << series.color << "\"/>\n";
            if (value > yMax) {
                out << "<text x=\"" << x + 0.46 * barWidth << "\" y=\"" << top + 12
                    << "\" text-anchor=\"middle\" font-size=\"10\">" << format(value, 1.0)
                    << "</text>\n";
            }
        }
        const double cx = left + groupWidth * (static_cast<double>(g) + 0.5);
        out << "<text transform=\"translate(" << cx << "," << top + plotHeight + 12
            << ") rotate(-35)\" text-anchor=\"end\">" << escape(spec.categories[g])
            << "</text>\n";
    }
    double legendY = top + 10;
    for (const auto& s : spec.series) {
        const double lx = left + plotWidth + 14;
        out << "<rect x=\"" << lx << "\" y=\"" << legendY - 7 << "\" width=\"18\" height=\"10\" fill=\""
            << s.color << "\"/>\n";
        out << "<text x=\"" << lx + 26 << "\" y=\"" << legendY + 3 << "\">" << escape(s.label)
            << "</text>\n";
        legendY += 20;
    }
    out << "</svg>\n";
}

}  // namespace stiffness_study
