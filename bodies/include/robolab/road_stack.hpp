#pragma once

#include <prediction_lab/forecaster.hpp>
#include <robolab/road_perception.hpp>
#include <map>
#include <optional>
#include <set>
#include <tuple>

namespace robolab::road {
constexpr std::array<double, 3> horizons{.5, 1., 2.};
struct Track {
    std::string id, kind;
    Point xy, velocity;
    double sigma, age;
    std::array<Point, 3> future;
};

class Tracker {
    struct Memory {
        std::string kind;
        robotics_belief::MotionFilter filter;
        Stamp last;
        std::vector<prediction_lab::Observation> history;
    };
    std::map<int, Memory> states_;
    int id_ = 0;
    prediction_lab::Forecaster predict_{"adaptive"};

  public:
    std::vector<Track> update(Stamp ns, const std::vector<Detection> &detections) {
        std::erase_if(states_, [ns](const auto &pair) {
            const auto &m = pair.second;
            return ns - m.last > (m.history.size() < 3 ? 0
                                  : m.kind == "person" ? 500'000'000
                                                       : 230'000'000) &&
                   ns - m.last > 34'000'000;
        });
        std::vector<std::tuple<double, int, int>> pairs;
        for (auto &[id, m] : states_) {
            const auto &q = m.filter.state();
            for (int i = 0; i < static_cast<int>(detections.size()); ++i) {
                const auto &d = detections[i];
                if (d.kind != m.kind)
                    continue;
                const double error = std::hypot(q.position[0] + q.velocity[0] / 30 - d.xy[0],
                                                q.position[1] + q.velocity[1] / 30 - d.xy[1]);
                if (error < (m.kind == "person" ? .52 : 2.4))
                    pairs.emplace_back(error, id, i);
            }
        }
        std::sort(pairs.begin(), pairs.end());
        std::set<int> matched;
        std::vector<bool> used(detections.size());
        for (auto [err, id, i] : pairs) {
            if (used[i] || matched.contains(id))
                continue;
            auto &m = states_.at(id);
            const auto &d = detections[i];
            m.filter.step(ns, d.kind == "person" ? 4. : 100., d.xy, d.variance);
            m.last = ns;
            used[i] = true;
            matched.insert(id);
        }
        for (int i = 0; i < static_cast<int>(detections.size()); ++i) {
            if (used[i])
                continue;
            const auto &d = detections[i];
            states_.emplace(
                ++id_,
                Memory{d.kind, {ns, d.xy, d.variance, {}, d.kind == "person" ? 4. : 625.}, ns, {}});
        }
        std::vector<Track> tracks;
        for (auto &[id, m] : states_) {
            const bool pedestrian = m.kind == "person";
            if (m.last != ns)
                m.filter.step(ns, pedestrian ? 4. : 100., {}, 0.);
            auto belief = m.filter.state();
            const double age = (ns - m.last) * 1e-9;
            Track t{std::to_string(id),
                    m.kind,
                    belief.position,
                    belief.velocity,
                    std::sqrt(belief.variance),
                    age,
                    {}};
            auto &h = m.history;
            h.push_back({ns, t.xy});
            if (h.size() > 16)
                h.erase(h.begin());
            for (auto &q : t.future)
                q = t.xy;
            if (h.size() >= 2) {
                auto forecasts = predict_.predict(h, horizons);
                for (std::size_t i = 0; i < horizons.size(); ++i) {
                    for (int k = 0; k < 2; ++k) {
                        // Bound extrapolation of a noisy partial surface by
                        // the filtered velocity and a maneuver envelope.
                        const double center = t.xy[k] + horizons[i] * t.velocity[k];
                        const double margin = (pedestrian ? .5 : 2.) * horizons[i] * horizons[i];
                        t.future[i][k] =
                            std::clamp(forecasts[i].position[k], center - margin, center + margin);
                    }
                }
            }
            if (t.age > 0. && std::ranges::any_of(detections, [&](const auto &d) {
                    return d.kind == m.kind && std::hypot(d.xy[0] - t.xy[0], d.xy[1] - t.xy[1]) <
                                                   (pedestrian ? .52 : 2.9);
                }))
                continue;
            tracks.push_back(t);
        }
        return tracks;
    }
};

struct Report {
    Pose pose;
    Perception vision;
    std::vector<Track> tracks;
    double risk = 0.;
    std::string override = "none";
};

// Route restrictions are evaluated against estimated pose. Replacing the
// whole value also clears any restriction left over from an earlier task.
struct Constraints {
    bool hold = false;
    double speed = 0.;
    std::optional<double> stop_x;
    bool keep_lane = false;
};

// This boundary accepts only sensor readings, a static route and an experiment
// profile. Neither a simulator handle nor its dynamic actors are available.
class Stack {
    // Normalize the route to static geometry. The same motorway policy
    // must react to slow traffic and unexpected braking without a drill ID.
    static sim::Layout route(sim::Layout layout) {
        const auto &j = layout.junction;
        layout.scenario = j == "motorway"    ? "highway"
                          : j == "ramp"      ? "merge"
                          : j == "crosswalk" ? "crosswalk"
                                             : "city";
        return layout;
    }

    sim::Layout map_;
    Localizer localization_;
    Tracker tracking_;
    sim::detail::Driver planner_;
    int tick_ = 0;
    Report report_{};
    // A fast lead slowing to a crawl can leave the ego exposed to a
    // faster vehicle behind in the passing lane. Hold our lane through
    // the incident. The trigger uses only filtered positions and speeds.
    bool hold_lane_ = false;
    Constraints mission_;

    // Retain the driver's steering and all stronger braking requests, including
    // when another guard has already selected a lower target speed.
    sim::detail::Plan limit(sim::detail::Plan cmd) const {
        const auto &pose = report_.pose;
        if (mission_.speed > 0. && cmd.target > mission_.speed) {
            cmd.target = mission_.speed;
            // Same proportional speed controller as the driver, reserving
            // the wheel sensor's 0.04 m/s error at the ceiling.
            const double a = 1.6 * (cmd.target - .04 - pose.speed);
            cmd.accel = std::min(cmd.accel, std::max(-6., a));
        }
        if (!mission_.hold && !mission_.stop_x)
            return cmd;

        const double x = mission_.hold ? pose.x : *mission_.stop_x;
        const double remaining = x - pose.x;
        const bool immediate = remaining <= .06;
        // Shorten the displayed route without extending a nearer safety stop.
        if (immediate) {
            cmd.path = {{pose.x, pose.y}};
        } else if (!cmd.path.empty() && x < cmd.path.back()[0]) {
            auto next = std::upper_bound(cmd.path.begin(), cmd.path.end(), x,
                                         [](double v, const Point &p) { return v < p[0]; });
            if (next != cmd.path.begin()) {
                const auto &p = *(next - 1);
                const double u = (x - p[0]) / ((*next)[0] - p[0]);
                *next = {x, std::lerp(p[1], (*next)[1], u)};
                cmd.path.erase(next + 1, cmd.path.end());
            }
        }
        // Cruise until the 3 m/s² stopping envelope, allowing one control
        // interval to react. Late requests saturate at the 6 m/s² limit.
        if (immediate || remaining <= pose.speed * pose.speed / 6. + pose.speed / 30. + .04) {
            const double a = sim::detail::stop_accel(pose.speed, immediate ? 0. : remaining - .03);
            cmd.accel = std::min(cmd.accel, a);
            cmd.target = 0.;
            if (report_.override == "none" && cmd.decision != "stop" && cmd.decision != "yield" &&
                cmd.decision != "brake")
                cmd.decision = mission_.hold ? "hold" : "mission stop";
        }
        return cmd;
    }

  public:
    Stack(const sim::Layout &layout, bool cautious)
        : map_(route(layout)), localization_(map_), planner_(cautious, map_) {}

    const Report &report() const { return report_; }

    void constrain(Constraints next = {}) {
        if (!std::isfinite(next.speed) ||
            (next.speed != 0. && (next.speed < 1. || next.speed > 25.)) ||
            (next.stop_x && !std::isfinite(*next.stop_x)))
            throw std::invalid_argument("Expected speed 0 or 1–25 m/s and a finite stop coordinate");
        mission_ = next;
    }

    sim::detail::Plan step(int tick, const sim::Sensors &sample) {
        if (tick != tick_)
            throw std::invalid_argument("Discontinuous sensor clock");
        const Stamp ns = tick * 1'000'000'000LL / 30;
        const auto &mode = map_.scenario;
        const bool city = mode == "city", street = city || mode == "crosswalk";
        auto pose = localization_.update(ns, sample);
        auto vision = perceive(sample, pose, map_);
        auto tracks = tracking_.update(ns, vision.detections);
        report_ = {pose, std::move(vision), std::move(tracks)};
        ++tick_;
        const sim::Actor ego{"vehicle", "ego", pose.x, pose.y, pose.yaw, pose.speed, 4.5, 1.85};
        const auto &light = report_.vision.signal;
        // Fail closed on missing streams, independent of the evaluator's
        // state. Still report available measurements and propagated belief.
        if (sample.rgb.empty() || sample.ranges.empty() || pose.sigma > .35) {
            report_.override = pose.sigma > .35 ? "localization" : "sensor outage";
            return {"sensor stop", 0., -std::min(6., pose.speed * 30), 0., {{pose.x, pose.y}}};
        }

        std::vector<sim::Actor> actors;
        for (const auto &t : report_.tracks) {
            const bool walker = t.kind == "person", truck = t.kind == "truck";
            const double buffer = std::min(.65, 2 * (pose.sigma + t.sigma));
            const auto [x, y] = t.xy;
            const double vy = std::abs(t.velocity[1]) < .35 ? 0. : t.velocity[1];
            // Blend 1 s predicted progress with current velocity for following
            // and gap checks. A new track has no reliable velocity initially.
            const double vx = std::clamp(.7 * t.velocity[0] + .3 * (t.future[1][0] - x), -30., 35.);
            const double speed = walker ? std::abs(vy) : std::max(0., vx);
            actors.push_back({t.id, t.kind, x, y, walker ? std::atan2(vy, 0.) : 0., speed,
                              (walker  ? .56
                               : truck ? 8.
                                       : 4.4) +
                                  buffer,
                              walker  ? .56
                              : truck ? 2.3
                                      : 1.8});
            for (std::size_t i = 0; i < horizons.size(); ++i) {
                const double dx = std::abs(t.future[i][0] - (pose.x + pose.speed * horizons[i]));
                const double dy = std::abs(t.future[i][1] - pose.y);
                const auto &a = actors.back();
                const double gap =
                    std::max(dx - (a.length + ego.length) / 2, dy - (a.width + ego.width) / 2);
                const double scale = .4 + buffer + .2 * horizons[i];
                report_.risk = std::max(report_.risk, std::exp(-std::max(0., gap) / scale));
            }
        }
        const bool unknown = light == "unknown" && pose.x < map_.offset - 10.;
        // Avoid committing to a lane change during the velocity warm-up.
        if (!street && tick < 8)
            return limit({"observe", pose.speed, 0., 0., {{pose.x, pose.y}, {pose.x + 10, pose.y}}});
        if (mode == "highway" && std::ranges::any_of(actors, [&](const auto &a) {
                const double dx = a.x - pose.x;
                return dx > 0 && dx < 45 && std::abs(a.y - pose.y) < 1.5 && a.speed < 10. &&
                       pose.speed - a.speed > 2.;
            }))
            hold_lane_ = true;
        // The existing driver's "braking" policy permits stronger
        // deceleration and inhibits initiating a new pass.
        const bool no_pass = hold_lane_ ||
                             (mode == "highway" && (mission_.keep_lane || mission_.hold));
        auto cmd = planner_.plan(no_pass ? "braking" : mode, {ego, actors, unknown ? "red" : light});
        if (unknown)
            report_.override = "signal unknown";
        if (street && cmd.decision == "cruise" && pose.x < map_.offset - (city ? 9.5 : 3.) &&
            std::ranges::any_of(
                report_.tracks,
                [&](const auto &t) {
                    return t.kind == "person" && std::abs(t.xy[1]) < map_.lane + .44 + 2 * t.sigma;
                })) {
            cmd.decision = "yield";
            cmd.target = 0.;
            cmd.path = {{pose.x, pose.y}};
            cmd.accel = -std::min(6., pose.speed * 30);
            report_.override = "pedestrian";
        }
        if (!street && cmd.decision != "change lane" && cmd.decision != "merge" &&
            report_.risk > .92 && cmd.accel > -3.) {
            cmd.accel = -std::min(4., pose.speed * 30.);
            cmd.target = std::max(0., pose.speed - 3.);
            cmd.decision = "brake";
            report_.override = "collision risk";
        }
        return limit(std::move(cmd));
    }
};
} // namespace robolab::road
