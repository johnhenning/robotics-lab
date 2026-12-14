#pragma once

#include <reasoning_lab/lookahead.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace warehouse {

// Owned values keep recorded decisions independent of the next sensor tick.
struct Event {
    std::int64_t tick;
    std::pair<double, double> goal;
    std::pair<double, double> position;
    bool localized;
    std::string route;
    std::optional<std::int64_t> hazard;
    std::size_t scan_count;
    std::optional<std::string> previous_limit;
    double distance_m;
    int waited_ticks;
    std::optional<std::string> previous_action;
    std::optional<double> progress_m;
    std::optional<std::string> veto;
    std::string request;
    std::optional<reasoning_lab::Costs> costs;
    int horizon;
    std::string action;
    std::string reason;
    std::string policy;
};

using Policy = std::function<std::string(const Event&)>;

struct PolicyBudgetExhausted : std::runtime_error {
    using std::runtime_error::runtime_error;
    PolicyBudgetExhausted() : std::runtime_error("Policy budget exhausted") {}
};

// One instance per simulated episode. Only a fresh, feasible detour choice
// may call an injected policy. All other decisions stay local.
class Agent {
    int detour_;
    int horizon_;
    std::int64_t tick_ = -1;
    std::optional<std::pair<double, double>> goal_;
    std::optional<std::int64_t> hazard_;
    std::optional<std::string> action_;
    double distance_ = 0;
    int waited_ = 0;

    static void choose(Event& e, const Policy& policy) {
        if (!e.costs->hold) {
            e.action = "replan";
            e.reason = "Wait budget exhausted";
            return;
        }
        // The Python cost dictionary inserts replan first. Preserve that tie break.
        const auto best = *e.costs->hold < e.costs->replan ? "hold" : "replan";
        if (!policy) {
            e.action = best;
            e.reason = "Minimum expected delay";
            return;
        }
        try {
            const auto choice = policy(e);
            if (choice == "hold" || choice == "replan") {
                e.action = choice;
                e.reason = "Policy selection";
            } else {
                e.action = "hold";
                e.reason = "Invalid policy choice";
            }
        } catch (const PolicyBudgetExhausted&) {
            e.action = best;
            e.reason = "Policy budget exhausted, using lookahead";
        } catch (...) {
            e.action = "hold";
            e.reason = "Policy failed";
        }
    }

public:
    explicit Agent(int detour_ticks = 5, int budget = 12) : detour_(detour_ticks) {
        if (detour_ticks < 1 || detour_ticks > 60 || budget < 1 || budget > 60)
            throw std::invalid_argument("Expected tick counts in [1, 60]");
        horizon_ = std::min(budget - 1, 12);
    }

    Event step(std::int64_t tick, std::pair<double, double> goal,
               std::pair<double, double> position, bool localized, std::string route,
               std::optional<std::int64_t> hazard, std::size_t scan_count,
               std::optional<std::string> previous_limit, const Policy& policy = {},
               std::string policy_name = "lookahead") {
        if (tick <= tick_) throw std::invalid_argument("Expected increasing nonnegative ticks");
        if (route != "continue" && route != "arrived" && route != "yield" &&
            route != "clear_lane" && route != "detour")
            throw std::invalid_argument("Unknown route");
        if (policy && policy_name.find_first_not_of(" \t\r\n\f\v") == std::string::npos)
            throw std::invalid_argument("Expected a named policy");
        const double distance = std::hypot(position.first - goal.first, position.second - goal.second);
        if (!std::isfinite(distance)) throw std::invalid_argument("Invalid distance");

        const bool same_goal = goal_ == goal;
        const bool same_leg = same_goal && hazard_ == hazard;
        const bool committed = same_leg && action_ == "replan" && !previous_limit;
        Event e{tick, goal, position, localized, std::move(route), hazard, scan_count,
                std::move(previous_limit), distance, same_leg ? waited_ : 0, action_,
                {}, {}, {}, {}, horizon_, {}, {}, policy ? std::move(policy_name) : "lookahead"};
        if (same_goal) e.progress_m = distance_ - distance;

        // Record the planner request even when the sensor-health veto wins.
        if (e.route == "yield") {
            e.request = "hold";
            e.reason = "Local planner yield";
        } else if (e.route == "arrived") {
            e.request = "complete";
            e.reason = "Local planner confirmed arrival";
        } else if (e.route == "detour") {
            e.request = committed ? "replan" : "evaluate";
            if (committed) e.reason = "Continue accepted detour";
        } else {
            e.request = "follow";
            e.reason = "Follow local waypoint";
        }
        if (!localized || !scan_count) {
            e.action = localized ? "hold" : "relocalize";
            e.veto = e.action;
            e.reason = localized ? "No scan returns" : "Pose unavailable";
        } else if (e.request == "evaluate") {
            e.costs = reasoning_lab::costs(e.waited_ticks, horizon_, detour_);
            choose(e, policy);
        } else {
            e.action = e.request;
        }

        waited_ = e.route == "detour" && scan_count && e.action == "hold" ? e.waited_ticks + 1 : 0;
        tick_ = tick;
        goal_ = goal;
        hazard_ = hazard;
        action_ = e.action;
        distance_ = distance;
        return e;
    }
};

}  // namespace warehouse
