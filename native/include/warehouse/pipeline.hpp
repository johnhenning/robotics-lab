#pragma once

#include "agent.hpp"
#include "candidate.hpp"
#include "gate.hpp"
#include "guidance.hpp"
#include "risk.hpp"
#include "sensing.hpp"
#include "task.hpp"
#include <control_lab/planar_controller.hpp>

#include <chrono>
#include <map>
#include <utility>

namespace warehouse {
struct Settings {
    Ray initial;
    double length, wall;
    std::string estimation, belief, prediction;
    perception_lab::Segmenter segmenter;
    bool pass_memory, supervised, agent;
    int delay;
};

struct Frame {
    Scene scene;
    motion_planning_lab::Route route;
    std::optional<Velocity> box;
    std::optional<Event> event;
    Velocity action;
    std::string advisory, decision;
    Audit next;
    std::map<std::string, std::vector<double>> risk;
    std::vector<Ray> path;
    TaskTransition task;
};

// No Python or simulator types. An optional strategy is the sole user
// callback and is reached only when the route admits two recovery choices.
class Pipeline {
    Sensing sensing_;
    Guidance guidance_;
    Gate gate_;
    Agent agent_;
    Task task_;
    bool reasoning_;
    std::string method_ = "baseline";
    control_lab::PlanarController controller_{method_, 30};
    std::int64_t next_tick_ = 0;
    bool braked_ = false;

    std::optional<std::string> feedback() const {
        const auto& reason = gate_.pending().reason;
        if (reason != "accepted" && reason != "stationary" && reason != "legacy")
            return reason;
        if (braked_) return "brake";
        return {};
    }

public:
    explicit Pipeline(const Settings& s)
        : sensing_(s.initial, s.length, s.wall, s.estimation, s.belief, s.segmenter, s.prediction),
          guidance_(s.pass_memory), gate_(s.delay, s.supervised), reasoning_(s.agent) {
        if (s.agent && !s.supervised)
            throw std::invalid_argument("Agent decisions require supervised safety");
    }

    Audit intervene(std::optional<Velocity> manual, bool edited) {
        gate_.intervene(manual, edited);
        return gate_.pending();
    }

    Frame step(std::int64_t tick, std::int64_t ns, Ray delta, std::span<const Ray> raw,
               Velocity goal, double cap, bool interactive, const std::string& controller,
               const Policy& policy = {}, const std::string& policy_name = "lookahead") {
        if (tick != next_tick_ || tick > 540 || ns != (tick * 1'000'000'000 + 15) / 30)
            throw std::invalid_argument("Expected the next aligned warehouse observation");
        if (policy && (!reasoning_ || policy_name.find_first_not_of(" \t\r\n\f\v") == std::string::npos))
            throw std::invalid_argument("Expected agent mode and a named policy");
        if (!std::isfinite(cap) || cap <= 0 || cap > 1.5 ||
            !std::isfinite(goal.first) || !std::isfinite(goal.second))
            throw std::invalid_argument("Invalid simulation goal or speed cap");
        if (method_ != controller) {
            controller_ = control_lab::PlanarController(controller, 30);
            method_ = controller;
        }
        // Preserve the historical float32 perception stream and the independent
        // full-precision supervision input without a second transport call.
        std::vector<Ray> scan;
        scan.reserve(raw.size());
        for (const auto& [x, y] : raw)
            scan.push_back({static_cast<float>(x), static_cast<float>(y)});
        Frame f{};
        f.scene = sensing_.step(ns, delta, scan);
        ++next_tick_;
        using Clock = std::chrono::steady_clock;
        auto last = Clock::now();
        auto mark = [&](const char* label) {
            const auto now = Clock::now();
            f.scene.stages[label] = std::chrono::duration<double, std::milli>(now - last).count();
            last = now;
        };

        const auto& pose = f.scene.estimate;
        const Velocity xy{pose.mean[0], pose.mean[1]};
        f.route = guidance_.plan(xy, goal, f.scene.objects, pose.planner_margin,
                                 f.scene.tracks, scan, interactive, cap);
        f.box = guidance_.box();
        f.advisory = reasoning_lab::decide(pose.localized, f.route.decision == "detour");
        mark("Planning");
        if (reasoning_) {
            f.event = agent_.step(tick, goal, xy, pose.localized, f.route.decision,
                                  f.route.hazard, scan.size(), feedback(), policy, policy_name);
            mark("Reasoning");
        }

        f.action = controller_.step(xy, f.route.waypoint, cap);
        auto& label = f.decision;
        label = f.route.decision;
        if (f.event && f.event->action == "hold" && label != "yield") label = "hold";
        if (f.advisory == "relocalize") label = f.advisory;
        bool veto = label == "arrived" || label == "yield" || label == "hold" ||
                    label == "relocalize";
        if (veto) {
            controller_.reset();
            f.action = {};
        }
        braked_ = !veto && brake(f.action, scan);
        if (braked_) {
            label = "brake";
            f.action = {};
        }
        mark("Control");
        gate_.enqueue(ns, f.action, raw, veto || braked_);
        f.next = gate_.pending();
        mark("Safety");

        // Only the completed command is available to the diagnostics.
        f.risk = risks(f.scene, f.action);
        f.path = candidate(xy, goal, f.scene.cells, 0.08 + pose.planner_margin, interactive);
        f.task = task_.tick(ns, pose.localized, label);
        mark("Shadow");
        return f;
    }
};
} // namespace warehouse
