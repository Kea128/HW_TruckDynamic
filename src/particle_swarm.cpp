#include "truck_model/particle_swarm.hpp"

#include "truck_model/deterministic_random.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace truck_model {

SwarmResult particleSwarm(
    const std::function<double(const std::vector<double>&)>& cost,
    const std::vector<double>& lower,
    const std::vector<double>& upper,
    const SwarmOptions& options,
    const std::vector<double>* seedPoint) {
    const std::size_t n = lower.size();
    if (n == 0 || upper.size() != n || options.particles == 0) {
        throw std::invalid_argument("particleSwarm: invalid box or swarm size");
    }
    std::vector<double> width(n);
    for (std::size_t d = 0; d < n; ++d) {
        if (!(upper[d] > lower[d])) {
            throw std::invalid_argument("particleSwarm: empty box");
        }
        width[d] = upper[d] - lower[d];
    }
    DeterministicRandom random(options.seed);
    SwarmResult result;
    const auto evaluate = [&](const std::vector<double>& x) {
        ++result.evaluations;
        const double value = cost(x);
        return std::isfinite(value) ? value : std::numeric_limits<double>::infinity();
    };

    std::vector<std::vector<double>> position(options.particles, std::vector<double>(n));
    std::vector<std::vector<double>> velocity(options.particles, std::vector<double>(n));
    for (std::size_t i = 0; i < options.particles; ++i) {
        for (std::size_t d = 0; d < n; ++d) {
            position[i][d] = random.uniform(lower[d], upper[d]);
            velocity[i][d] = 0.1 * width[d] * random.uniform(-1.0, 1.0);
        }
    }
    if (seedPoint != nullptr && seedPoint->size() == n) {
        for (std::size_t d = 0; d < n; ++d) {
            position[0][d] = std::clamp((*seedPoint)[d], lower[d], upper[d]);
        }
    }
    auto personal = position;
    std::vector<double> personalCost(options.particles);
    std::size_t bestIndex = 0;
    for (std::size_t i = 0; i < options.particles; ++i) {
        personalCost[i] = evaluate(position[i]);
        if (personalCost[i] < personalCost[bestIndex]) {
            bestIndex = i;
        }
    }
    result.best = personal[bestIndex];
    result.bestCost = personalCost[bestIndex];

    // Ring (lbest) topology: each particle follows the best personal best of
    // itself and its two ring neighbours. A seeded or lucky particle then
    // spreads its pull one neighbour per iteration instead of collapsing the
    // whole swarm onto it, which is what traps the global-best form.
    const std::size_t count = options.particles;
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
    for (std::size_t iteration = 0; iteration < options.iterations; ++iteration) {
        const double previous = result.bestCost;
        std::vector<std::size_t> leader(count);
        for (std::size_t i = 0; i < count; ++i) {
            leader[i] = neighbourhoodBest(i);
        }
        for (std::size_t i = 0; i < options.particles; ++i) {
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
        double improvement = std::numeric_limits<double>::infinity();
        if (std::isfinite(previous)) {
            improvement = previous - result.bestCost;
            if (!options.absoluteStall) {
                improvement /= std::max(std::abs(previous), 1.0e-300);
            }
        }
        stall = improvement <= options.stallTolerance ? stall + 1 : 0;
        if (stall >= options.stallIterations) {
            break;
        }
    }
    return result;
}

}  // namespace truck_model
