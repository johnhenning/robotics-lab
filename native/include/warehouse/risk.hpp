#pragma once

#include <warehouse/sensing.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace warehouse {
namespace risk_detail {

// Single-mode specialization of prediction_lab.risk.collision_probability.
// The warehouse uses a 47 cm combined radius and positive forecast sigmas.
inline double overlap(double distance, double sigma) {
    if (!std::isfinite(distance) || !std::isfinite(sigma) || sigma <= 0)
        throw std::invalid_argument("Invalid forecast distance or uncertainty");
    constexpr double radius = 0.47;
    const double r = radius / sigma;
    if (distance == 0) return -std::expm1(-0.5 * r * r);
    const double margin = (radius - distance) / sigma;
    if (std::abs(margin) >= 10) return margin > 0 ? 1. : 0.;
    const double d = distance / sigma;
    if (r < 1e-6) return 0.5 * r * r * std::exp(-0.5 * d * d);

    // Integrate the normal mass across a disc with midpoint quadrature,
    // reusing the 64 angular nodes for all tracks and horizons.
    constexpr double step = std::numbers::pi / 128;
    static const auto nodes = [] {
        std::array<std::pair<double, double>, 64> values;
        for (std::size_t i = 0; i < values.size(); ++i) {
            const double angle = (i + 0.5) * step;
            values[i] = {std::sin(angle), std::cos(angle)};
        }
        return values;
    }();
    const double limit = std::min(10., r);
    double sum = 0., correction = 0.;
    for (auto [s, c] : nodes) {
        const double y = limit * s;
        double half, upper;
        if (r <= 10) {
            half = r * c;
            upper = half - d;
        } else {
            const double ratio = y / r;
            half = r * std::sqrt(1 - ratio * ratio);
            upper = margin - y * y / (r + half);
        }
        const double mass = 0.5 * (std::erfc(-upper / std::numbers::sqrt2) -
                                   std::erfc((d + half) / std::numbers::sqrt2));
        const double term = std::exp(-0.5 * y * y) * mass * c;
        const double total = sum + term;
        correction += std::abs(sum) >= std::abs(term) ? (sum - total) + term : (term - total) + sum;
        sum = total;
    }
    const double p = std::sqrt(2 / std::numbers::pi) * limit * step * (sum + correction);
    return std::clamp(p, 0., 1.);
}
}  // namespace risk_detail

// Diagnostic only. Project constant ego velocity in world metres/second and
// combine independent ego and track uncertainty at each forecast target.
inline std::map<std::string, std::vector<double>>
risks(const Scene& scene, std::pair<double, double> velocity) {
    std::map<std::string, std::vector<double>> result;
    const auto [x, y] = scene.estimate.mean;
    const double ego_sigma = scene.estimate.planner_margin / 2;
    for (const auto& [id, path] : scene.forecasts) {
        if (path.empty() || !std::isfinite(ego_sigma) || ego_sigma < 0)
            throw std::invalid_argument("Missing forecasts or invalid ego uncertainty");
        const auto origin = path.front().origin_ns;
        auto previous = origin;
        auto& probabilities = result[std::to_string(id)];
        probabilities.reserve(path.size());
        for (const auto& f : path) {
            if (origin < 0 || f.origin_ns != origin || f.target_ns <= previous ||
                !std::isfinite(f.sigma_m) || f.sigma_m <= 0)
                throw std::invalid_argument("Mismatched forecast times or invalid uncertainty");
            previous = f.target_ns;
            const double horizon = (f.target_ns - origin) / 1e9;
            const double dx = f.position[0] - (x + velocity.first * horizon);
            const double dy = f.position[1] - (y + velocity.second * horizon);
            probabilities.push_back(risk_detail::overlap(std::hypot(dx, dy),
                                                          std::hypot(f.sigma_m, ego_sigma)));
        }
    }
    return result;
}
}  // namespace warehouse
