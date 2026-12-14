#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

namespace warehouse {
namespace candidate_grid {

// Fixed geometry of the warehouse diagnostic grid. Index by X first so
// integer IDs break priority ties in the same order as Python's (x,y).
constexpr int width = 50, height = 25, size = width * height;
constexpr double step = 0.2, bottom = -2.5;
using Point = std::array<double, 2>;
using Mask = std::array<bool, size>;

constexpr int id(int i, int j) { return i * height + j; }
inline int cell(double x, double y) {
    return id(static_cast<int>(std::floor(x / step)),
              static_cast<int>(std::floor((y - bottom) / step)));
}

inline constexpr auto centers = [] {
    std::array<Point, size> result{};
    for (int i = 0; i < width; ++i)
        for (int j = 0; j < height; ++j)
            result[id(i, j)] = {(i + 0.5) * step, bottom + (j + 0.5) * step};
    return result;
}();

inline void inflate(Mask& blocked, double x, double y, double padding) {
    // Skip distant returns before converting unbounded coordinates to indices.
    if (x < -padding - step || x > 10 + padding + step ||
        std::abs(y) > 2.5 + padding + step) return;
    const int u = static_cast<int>(std::floor(x / step));
    const int v = static_cast<int>(std::floor((y - bottom) / step));
    const int span = static_cast<int>(std::ceil(padding / step)) + 2;
    for (int i = std::max(0, u - span); i <= std::min(width - 1, u + span); ++i) {
        const double dx = std::max(0., std::abs(centers[id(i, 0)][0] - x) - step);
        if (dx > padding) continue;
        for (int j = std::max(0, v - span); j <= std::min(height - 1, v + span); ++j) {
            const int k = id(i, j);
            if (blocked[k]) continue;
            const double dy = std::max(0., std::abs(centers[k][1] - y) - step);
            if (std::hypot(dx, dy) <= padding) blocked[k] = true;
        }
    }
}

inline std::vector<Point> search(Point start, Point goal, const Mask& blocked) {
    const int source = cell(start[0], start[1]), target = cell(goal[0], goal[1]);
    if (blocked[source] || blocked[target]) return {};
    if (start == goal) return {start};
    if (source == target) return {start, goal};

    Mask closed = blocked;
    std::array<double, size> cost;
    cost.fill(std::numeric_limits<double>::infinity());
    std::array<int, size> parent{};
    using Entry = std::tuple<double, double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<>> open;
    cost[source] = 0;
    open.emplace(0., 0., source);
    const double diagonal = std::sqrt(2.);
    while (!open.empty()) {
        const int k = std::get<2>(open.top());
        open.pop();
        if (closed[k]) continue;
        if (k == target) {
            std::vector<Point> path{goal};
            for (int p = parent[k]; p != source; p = parent[p]) path.push_back(centers[p]);
            path.push_back(start);
            std::reverse(path.begin(), path.end());
            return path;
        }
        closed[k] = true;
        const int x = k / height, y = k % height;
        for (int i = std::max(0, x - 1); i <= std::min(width - 1, x + 1); ++i) {
            for (int j = std::max(0, y - 1); j <= std::min(height - 1, y + 1); ++j) {
                const int node = id(i, j);
                if (closed[node]) continue;
                const bool corner = i != x && j != y;
                if (corner && (blocked[id(i, y)] || blocked[id(x, j)])) continue;
                const double next = cost[k] + (corner ? diagonal : 1.);
                if (cost[node] <= next) continue;
                cost[node] = next;
                parent[node] = k;
                const int dx = std::abs(target / height - i), dy = std::abs(target % height - j);
                // Match the separate Python multiply and add even with FMA enabled.
                const volatile double correction = (diagonal - 1.) * std::min(dx, dy);
                const double h = std::max(dx, dy) + correction;
                open.emplace(next + h, h, node);
            }
        }
    }
    return {};
}
}  // namespace candidate_grid

// Diagnostic only. Use the caller's full additional margin, including uncertainty.
inline std::vector<std::array<double, 2>>
candidate(std::pair<double, double> xy, std::pair<double, double> goal,
          const std::vector<std::array<double, 3>>& cells, double margin, bool interactive) {
    using namespace candidate_grid;
    for (double value : {xy.first, xy.second, goal.first, goal.second, margin})
        if (!std::isfinite(value)) throw std::invalid_argument("Non-finite planning geometry");
    if (margin < 0) throw std::invalid_argument("Invalid planning margin");
    const double padding = 0.24 + margin;
    const auto inside = [padding](double x, double y) {
        return x > padding && x < 10 - padding &&
               y > bottom + padding && y < 2.5 - padding;
    };
    if (!inside(xy.first, xy.second) || !inside(goal.first, goal.second)) return {};
    Mask blocked;
    for (int i = 0; i < size; ++i)
        blocked[i] = !inside(centers[i][0], centers[i][1]);
    for (const auto& [x, y, probability] : cells) {
        if (!std::isfinite(x) || !std::isfinite(y) || !(probability >= 0 && probability <= 1))
            throw std::invalid_argument("Invalid occupied cell");
        inflate(blocked, x, y, padding);
        if (!interactive) continue;
        // Reserve a metre behind the visible surface along the dominant bearing.
        const double dx = x - xy.first, dy = y - xy.second;
        const bool horizontal = std::abs(dx) >= std::abs(dy);
        for (double offset : {step, 2 * step, 3 * step, 4 * step, 5 * step}) {
            if (horizontal) inflate(blocked, x + (dx >= 0 ? offset : -offset), y, padding);
            else inflate(blocked, x, y + (dy >= 0 ? offset : -offset), padding);
        }
    }
    return search({xy.first, xy.second}, {goal.first, goal.second}, blocked);
}
}  // namespace warehouse
