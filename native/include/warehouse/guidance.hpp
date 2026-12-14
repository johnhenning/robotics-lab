#pragma once

#include <motion_planning_lab/route.hpp>
#include <perception_lab/tracking.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace warehouse {

// Final legacy check in the cart frame, independent of track history.
inline bool brake(std::pair<double, double> velocity,
                  std::span<const std::array<double, 2>> scan) {
    const auto [vx, vy] = velocity;
    const double speed = std::hypot(vx, vy);
    if (!std::isfinite(speed)) throw std::invalid_argument("Invalid velocity");
    if (speed == 0) return false;
    const double ux = vx / speed, uy = vy / speed;
    for (const auto& p : scan) {
        perception_lab::check(p);
        const double along = p[0] * ux + p[1] * uy;
        if (along > 0 && along <= 0.10 * speed + 0.28 &&
            std::abs(-p[0] * uy + p[1] * ux) < 0.27)
            return true;
    }
    return false;
}

// One instance per simulated episode. Positions and velocities are world-frame
// estimates in m and m/s. Scan offsets are cart-relative, with fixed heading.
class Guidance {
    using XY = std::pair<double, double>;
    using Hazard = std::optional<std::int64_t>;
    using Rays = std::span<const std::array<double, 2>>;
    using Tracks = std::span<const perception_lab::Track>;

    motion_planning_lab::RoutePlanner planner_;
    Hazard threat_;
    struct Escape {
        double start_x;
        int sign;
    };
    std::optional<Escape> escape_;

    // Distance at closest approach in [0, 1.5 s], projected onto the
    // relative-velocity segment. A candidate escape has no Y velocity.
    static double closest_approach(XY xy, double speed_x, const perception_lab::Track& track) {
        const double x = track.position[0] - xy.first, y = track.position[1] - xy.second;
        const double vx = speed_x - (*track.velocity)[0], vy = -(*track.velocity)[1];
        const double speed = std::hypot(vx, vy);
        const double now = std::hypot(x, y);
        if (!std::isfinite(now) || !std::isfinite(speed))
            throw std::invalid_argument("Invalid relative state");
        if (speed == 0) return now;
        const double ux = vx / speed, uy = vy / speed;
        const double t = std::clamp((x * ux + y * uy) / speed, 0.0, 1.5);
        if (t > 0 && t < 1.5) return std::abs(x * uy - y * ux);
        return std::hypot(x - vx * t, y - vy * t);
    }

    static double gap(XY xy, double speed_x, Tracks tracks, double margin, Hazard hazard = {}) {
        double result = std::numeric_limits<double>::infinity();
        for (const auto& tr : tracks) {
            if (hazard && !std::cmp_equal(*hazard, tr.track_id)) continue;
            if (!tr.velocity || std::hypot((*tr.velocity)[0], (*tr.velocity)[1]) <= 0.19)
                continue;
            result = std::min(result, closest_approach(xy, speed_x, tr) - (0.55 + margin));
        }
        return std::isinf(result) ? 10.0 : result;
    }

    static bool blocked(Rays scan, int sign) {
        return std::any_of(scan.begin(), scan.end(), [sign](const auto& p) {
            const double along = sign * p[0];
            return along > 0 && along < 1.25 && std::abs(p[1]) < 0.40;
        });
    }

public:
    explicit Guidance(bool pass_memory) : planner_(pass_memory) {}

    auto box() const { return planner_.box(); }

    motion_planning_lab::Route plan(XY xy, XY goal,
                                    std::span<const motion_planning_lab::Track> objects,
                                    double margin, Tracks tracks, Rays scan,
                                    bool interactive, double speed_cap) {
        if (!std::isfinite(speed_cap) || speed_cap <= 0)
            throw std::invalid_argument("Invalid speed cap");
        if (interactive) {
            for (const auto& p : scan) perception_lab::check(p);
            for (const auto& tr : tracks) {
                perception_lab::check(tr.position);
                if (tr.velocity) perception_lab::check(*tr.velocity);
            }
        }
        auto route = planner_.plan(xy, goal, objects, margin);
        if (!interactive || route.decision != "yield") {
            threat_.reset();
            escape_.reset();
            return route;
        }

        const auto [x, y] = xy;
        const Hazard conflict = gap(xy, 0, tracks, margin, route.hazard) < 0
                                    ? route.hazard : std::nullopt;
        if (escape_ && std::abs(escape_->start_x - x) >= 0.72) escape_.reset();
        const bool confirmed = conflict && conflict == threat_;
        threat_ = conflict;
        if (scan.size() >= 120 && (escape_ || confirmed)) {
            // Re-check both directions every tick. Keep a feasible escape,
            // then favor greater separation and finally positive X on ties.
            std::optional<std::tuple<bool, double, int>> best;
            for (int sign : {1, -1}) {
                if (blocked(scan, sign)) continue;
                const double clearance = gap(xy, sign * speed_cap, tracks, margin);
                if (clearance <= 0) continue;
                const auto candidate = std::tuple{escape_ && escape_->sign == sign, clearance, sign};
                if (!best || candidate > *best) best = candidate;
            }
            if (best) {
                const int sign = std::get<2>(*best);
                if (!escape_ || escape_->sign != sign) escape_ = Escape{x, sign};
                return {"clear_lane", {x + sign, y}, route.hazard};
            }
        }
        escape_.reset();
        return route;
    }
};

}  // namespace warehouse
