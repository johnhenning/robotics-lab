#include <warehouse/agent.hpp>

#include <cassert>
#include <cmath>
#include <limits>

using warehouse::Agent;
using warehouse::Event;
using warehouse::Policy;

namespace {

void check_lookahead() {
    Agent agent;
    auto step = [&](int tick, int hazard, std::optional<std::string> limit = {}) {
        return agent.step(tick, {8, 0}, {tick * 0.25, 0}, true, "detour", hazard, 220, limit);
    };
    const auto first = step(0, 3);
    assert(first.action == "hold" && first.reason == "Minimum expected delay");
    assert(first.request == "evaluate" && !first.veto && !first.previous_action);
    assert(first.policy == "lookahead" && !first.progress_m && first.distance_m == 8);
    assert(first.waited_ticks == 0 && first.horizon == 11);
    assert(first.costs && first.costs->replan == 5 && first.costs->hold == 4.8);
    auto second = step(1, 3);
    assert(second.action == "hold" && second.previous_action == "hold");
    assert(second.waited_ticks == 1 && second.progress_m == 0.25);
    assert(step(2, 3).action == "replan");
    auto moving = step(3, 3);
    assert(!moving.costs && moving.request == "replan");
    assert(moving.action == "replan" && moving.reason == "Continue accepted detour");
    auto limited = step(4, 3, "brake");
    assert(limited.previous_limit == "brake" && limited.previous_action == "replan");
    assert(limited.action == "hold" && limited.waited_ticks == 0);
    auto changed = step(5, 4);
    assert(changed.waited_ticks == 0 && changed.progress_m == 0.25);
    auto new_goal = agent.step(6, {10, 0}, {0, 0}, true, "detour", 4, 220, {});
    assert(!new_goal.progress_m && new_goal.waited_ticks == 0);
    assert(first.distance_m == 8 && first.tick == 0 && first.hazard == 3);
}

void check_directives() {
    Agent agent;
    int calls = 0;
    Policy policy = [&](const Event& e) {
        ++calls;
        assert(e.tick == 6 && e.policy == "probe" && e.costs && e.costs->hold);
        assert(e.waited_ticks == 0 && !e.hazard && !e.veto && e.request == "evaluate");
        assert(e.action.empty() && e.reason.empty());
        return "replan";
    };
    auto step = [&](int tick, std::string route, bool localized = true, int count = 3) {
        return agent.step(tick, {1, 0}, {0, 0}, localized, route, {}, count, {}, policy, "probe");
    };
    auto veto = step(0, "arrived", false, 0);
    assert(veto.veto == "relocalize" && veto.action == "relocalize");
    assert(veto.request == "complete" && veto.reason == "Pose unavailable");
    assert(step(1, "continue").action == "follow");
    assert(step(2, "clear_lane").action == "follow");
    assert(step(3, "yield").reason == "Local planner yield");
    assert(step(4, "arrived").action == "complete");
    auto blind = step(5, "detour", true, 0);
    assert(!blind.costs && blind.veto == "hold" && blind.reason == "No scan returns");
    assert(step(6, "detour").reason == "Policy selection");
    assert(step(7, "detour").reason == "Continue accepted detour");
    assert(calls == 1);
}

void check_recovery() {
    int calls = 0;
    Policy fail = [&](const Event&) -> std::string {
        ++calls;
        throw std::runtime_error("private diagnostic");
    };
    Agent agent(5, 2);
    auto step = [&](int tick, const Policy& policy) {
        return agent.step(tick, {1, 0}, {0, 0}, true, "detour", 7, 3, {}, policy);
    };
    auto failure = step(0, fail);
    assert(failure.action == "hold" && failure.reason == "Policy failed");
    auto exhausted = step(1, fail);
    assert(exhausted.action == "replan" && exhausted.reason == "Wait budget exhausted");
    assert(exhausted.costs && !exhausted.costs->hold && exhausted.waited_ticks == 1);
    assert(calls == 1);
    agent = Agent();
    auto invalid = step(0, [](const Event&) { return "follow"; });
    assert(invalid.reason == "Invalid policy choice" && invalid.action == "hold");
    Policy spent = [](const Event&) -> std::string { throw warehouse::PolicyBudgetExhausted(); };
    auto fallback = step(1, spent);
    assert(fallback.reason == "Policy budget exhausted, using lookahead");
    assert(fallback.action == "hold" && step(2, spent).action == "replan");
    // A one-tick horizon and five-tick detour give 1 + 5 * 4/5 = 5.
    agent = Agent(5, 2);
    auto tie = step(0, {});
    assert(tie.costs->hold == tie.costs->replan && tie.action == "replan");
}

template <typename F>
void rejects(F call) {
    try {
        call();
        assert(false);
    } catch (const std::invalid_argument&) {
    }
}

void check_inputs() {
    rejects([] { Agent(0); });
    rejects([] { Agent(5, 61); });
    Agent agent;
    rejects([&] { agent.step(-1, {}, {}, true, "continue", {}, 1, {}); });
    rejects([&] { agent.step(0, {}, {}, true, "unknown", {}, 1, {}); });
    const auto inf = std::numeric_limits<double>::infinity();
    rejects([&] { agent.step(0, {inf, 0}, {}, true, "continue", {}, 1, {}); });
    rejects([&] {
        agent.step(0, {}, {}, true, "detour", {}, 1, {}, [](const Event&) { return "hold"; }, " ");
    });
    auto first = agent.step(0, {3, 4}, {}, true, "continue", {}, 1, {});
    assert(!first.previous_action && first.distance_m == 5);
    rejects([&] { agent.step(0, {}, {}, true, "continue", {}, 1, {}); });
}

}  // namespace

int main() {
    check_lookahead();
    check_directives();
    check_recovery();
    check_inputs();
}
