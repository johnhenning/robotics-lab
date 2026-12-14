#pragma once

#include <perception_lab/segmentation.hpp>
#include <robotics_belief/motion.hpp>
#include <robotics_sim/road_sensors.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

namespace robolab::road {
namespace sim = robotics_sim::driving;
using Point = std::array<double, 2>;
using Stamp = std::int64_t;
using RGB = std::array<int, 3>;
constexpr int columns = 512, rows = 48, beams = 720;
constexpr double tau = std::numbers::pi * 2;

struct Pose {
    double x, y, yaw, speed, sigma, nis;
    int fixes;
};

inline Point rotate(Point p, double yaw) {
    return {p[0] * std::cos(yaw) - p[1] * std::sin(yaw),
            p[1] * std::cos(yaw) + p[0] * std::sin(yaw)};
}

// Geometric matching to a known grid of reflector locations. The observation
// contains only local returns. Missing marks and spurious returns are allowed.
class Localizer {
    double origin_;
    robotics_belief::MotionFilter filter_;
    double speed_ = 0., yaw_ = 0.;

  public:
    explicit Localizer(const sim::Layout &map)
        : origin_(map.offset), filter_(0, {map.start_x, map.start_y}, .04) {}

    Pose update(Stamp ns, const sim::Sensors &sample) {
        const double yaw = sample.yaw, speed = std::max(0., sample.speed);
        const Point delta = ns ? rotate({(speed + speed_) / 60., 0.}, (yaw + yaw_) / 2) : Point{};
        auto prior = filter_.state().position;
        for (int k = 0; k < 2; ++k)
            prior[k] += delta[k];
        std::array<std::vector<double>, 2> corrections;
        for (auto mark : sample.reflectors) {
            const auto p = rotate(mark, yaw);
            const double x = prior[0] + p[0], y = prior[1] + p[1];
            const double dx = origin_ + 12 * std::round((x - origin_) / 12) - x;
            const double dy = std::copysign(12., y) - y;
            if (std::hypot(dx, dy) > 0.85)
                continue;
            corrections[0].push_back(dx);
            corrections[1].push_back(dy);
        }
        std::optional<Point> fix;
        const int n = static_cast<int>(corrections[0].size());
        if (n) {
            for (int k = 0; k < 2; ++k) {
                auto &z = corrections[k];
                std::sort(z.begin(), z.end());
                prior[k] += (z[(n - 1) / 2] + z[n / 2]) * 0.5;
            }
            fix = prior;
        }
        // The initial fix also follows a prior, one nanosecond before tick 0.
        auto estimate = filter_.step(ns + 1, 0., fix, 0.0016, delta, ns ? 0.000016 : 0.);
        speed_ = speed;
        yaw_ = yaw;
        return {estimate.position[0],         estimate.position[1],      yaw, speed,
                std::sqrt(estimate.variance), estimate.nis.value_or(0.), n};
    }
};

enum Color { background, person, car, truck, red, green, amber };

inline Color classify(const RGB &p) {
    // Synthetic paints, with tolerance for RGB channel noise.
    constexpr RGB paints[] = {{0, 0, 0},     {218, 61, 204}, {44, 132, 229}, {58, 215, 215},
                              {245, 46, 40}, {34, 229, 73},  {247, 169, 35}};
    for (int i = 1; i <= amber; ++i)
        if (std::abs(p[0] - paints[i][0]) <= 12 && std::abs(p[1] - paints[i][1]) <= 12 &&
            std::abs(p[2] - paints[i][2]) <= 12)
            return static_cast<Color>(i);
    return background;
}

struct Detection {
    Point xy;
    std::string kind;
    double variance;
};

struct Perception {
    std::vector<Detection> detections;
    std::vector<Point> scan;
    std::string signal;
    int hits = 0;
};

inline Perception perceive(const sim::Sensors &sample, const Pose &pose, const sim::Layout &map) {
    const bool signalized = map.scenario == "city";
    if ((!sample.rgb.empty() && sample.rgb.size() != columns * rows) ||
        (!sample.ranges.empty() && sample.ranges.size() != beams))
        throw std::invalid_argument("Unexpected sensor resolution");
    Perception result;
    result.signal = signalized ? "unknown" : "none";
    std::array<Color, columns> colors{};
    for (int x = 0; x < columns && !sample.rgb.empty(); ++x) {
        colors[x] = classify(sample.rgb[(rows / 2) * columns + x]);
        if (!signalized)
            continue;
        for (int y = 0; y < rows / 2; ++y) {
            const auto hue = classify(sample.rgb[y * columns + x]);
            if (hue == green)
                result.signal = "green";
            if (hue == red)
                result.signal = "red";
            if (hue == amber)
                result.signal = "amber";
        }
    }
    // Image and scan share their optical centre. Partition laser points
    // by measured colour, then segment each class using metric range gaps.
    std::array<std::vector<Point>, 4> returns;
    for (int i = 0; i < static_cast<int>(sample.ranges.size()); ++i) {
        const double r = sample.ranges[i];
        if (r <= 0.)
            continue;
        const auto p = rotate({r, 0.}, tau * (0.5 - (i + .5) / beams));
        result.scan.push_back(p);
        const int col = static_cast<int>((i + .5) * columns / beams);
        const auto h = colors[col];
        if (h < person || h > truck)
            continue;
        // Reject colour bleed across depth discontinuities. A real return
        // should project to the same paint near the bottom of its silhouette.
        const int row = std::min(rows - 1, 24 + static_cast<int>(95. / r));
        if (row > 24 && classify(sample.rgb[(row - 1) * columns + col]) != h)
            continue;
        if (h == person && row + 3 < rows &&
            classify(sample.rgb[(row + 3) * columns + col]) == person)
            continue;
        returns[h].push_back(p);
    }
    result.hits = static_cast<int>(result.scan.size());
    for (int kind = person; kind <= truck; ++kind) {
        auto &points = returns[kind];
        if (points.empty())
            continue;
        // Avoid splitting a vehicle behind the camera across the panorama seam.
        double widest = 0.;
        std::size_t cut = 0;
        for (std::size_t j = 0; j < points.size(); ++j) {
            const auto &a = points[(j + points.size() - 1) % points.size()];
            const auto &b = points[j];
            const double gap = std::hypot(a[0] - b[0], a[1] - b[1]);
            if (gap > widest) {
                widest = gap;
                cut = j;
            }
        }
        std::rotate(points.begin(), points.begin() + cut, points.end());
        const bool walker = kind == person;
        perception_lab::Segmenter segmenter{walker ? .47 : 1.5, 2, walker ? 1. : 9., 5., .16};
        auto clusters = segmenter.segment(points, {pose.x, pose.y, pose.yaw});
        std::stable_sort(clusters.begin(), clusters.end(),
                         [](const auto &a, const auto &b) { return a.hits > b.hits; });
        for (auto c : clusters) {
            const double length = walker ? .56 : kind == truck ? 8. : 4.4;
            const double width = walker ? .56 : kind == truck ? 2.3 : 1.8;
            // A cluster describes the visible surface, not the centre. Fit a
            // class-size prior to near faces with an axis-aligned road model.
            Point lo = c.position, hi = c.position;
            for (auto p : points) {
                auto q = rotate(p, pose.yaw);
                q[0] += pose.x;
                q[1] += pose.y;
                if (std::hypot(q[0] - c.position[0], q[1] - c.position[1]) > c.radius + 1e-5)
                    continue;
                for (int k = 0; k < 2; ++k) {
                    lo[k] = std::min(lo[k], q[k]);
                    hi[k] = std::max(hi[k], q[k]);
                }
            }
            const bool transverse =
                !walker && signalized && std::abs(c.position[0] - map.offset) < map.lane + .7 &&
                (hi[1] - lo[1] > width + .35 || std::abs(c.position[1]) > map.lane);
            const Point size = transverse ? Point{width, length} : Point{length, width};
            for (int k = 0; k < 2; ++k) {
                const double half = size[k] / 2;
                const double d = c.position[k] - (k ? pose.y : pose.x);
                const double missing = std::max(0., half - (hi[k] - lo[k]) / 2);
                if (std::abs(d) > half)
                    c.position[k] += std::copysign(missing, d);
            }
            // Fragments on opposite sides of an occluding pixel can describe
            // a single footprint. Keep the better-supported cluster first.
            const std::string label = walker ? "person" : kind == car ? "car" : "truck";
            if (std::ranges::any_of(result.detections, [&](const auto &d) {
                    return d.kind == label && std::abs(d.xy[0] - c.position[0]) < size[0] * .83 &&
                           std::abs(d.xy[1] - c.position[1]) < size[1] * .83;
                }))
                continue;
            result.detections.push_back(
                {c.position, label, (walker ? .0064 : .0225) + pose.sigma * pose.sigma});
        }
    }
    return result;
}
} // namespace robolab::road
