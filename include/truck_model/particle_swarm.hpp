#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <vector>

namespace truck_model {

// Particle swarm optimization in the constriction form (Clerc-Kennedy) with a
// ring topology (docs/5, section 6.6). The random sequence is the same on
// every toolchain; the trajectory can still differ where the cost differs in
// the last bit between math libraries.
struct SwarmOptions {
    std::size_t particles{24};
    std::size_t iterations{60};
    double inertia{0.7298};
    double cognitive{1.49618};
    double social{1.49618};
    // Velocity clamp as a fraction of each box width.
    double velocityLimit{0.2};
    std::uint64_t seed{7};
    // Stop after this many iterations in which the best cost falls by at most
    // stallTolerance times |best cost|, or by at most stallTolerance itself
    // when absoluteStall is set (for a -2 log-likelihood, whose constants
    // would otherwise set the threshold).
    std::size_t stallIterations{15};
    double stallTolerance{1.0e-6};
    bool absoluteStall{false};
};

struct SwarmResult {
    std::vector<double> best;
    double bestCost{std::numeric_limits<double>::infinity()};
    std::size_t evaluations{};
    std::size_t iterations{};
    std::vector<double> history;  // best cost after each iteration
};

// Minimizes `cost` over the box [lower, upper]. Non-finite costs count as
// +infinity, so infeasible points are simply never selected.
[[nodiscard]] SwarmResult particleSwarm(
    const std::function<double(const std::vector<double>&)>& cost,
    const std::vector<double>& lower,
    const std::vector<double>& upper,
    const SwarmOptions& options,
    const std::vector<double>* seedPoint = nullptr);

}  // namespace truck_model
