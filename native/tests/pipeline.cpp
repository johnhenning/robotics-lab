#include <warehouse/pipeline.hpp>

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace {
using namespace warehouse;
constexpr Velocity goal{9, 0};

Settings defaults() {
    return {{1, 0}, 10, 2.5, "median", "gaussian", "adaptive", {}, false, false, false, 0};
}

// Synthetic 360-degree range observations at (1, 0) inside the prior walls.
// Optionally replace rays hitting a stationary front face two metres ahead.
std::vector<Ray> walls(bool obstacle = false) {
    std::vector<Ray> scan;
    for (int i = -180; i < 180; ++i) {
        const double angle = i * std::numbers::pi / 180;
        const double x = std::cos(angle), y = std::sin(angle);
        double d = x > 0 ? 9 / x : -1 / x;
        if (y != 0) d = std::min(d, 2.5 / std::abs(y));
        if (obstacle && x > 0 && std::abs(2 * y / x) < 0.4) d = 2 / x;
        scan.push_back({d * x, d * y});
    }
    return scan;
}

void rejects(auto run) {
    try {
        run();
        assert(false);
    } catch (const std::invalid_argument&) {}
}

void timing_and_recovery() {
    auto config = defaults();
    config.agent = true;
    rejects([&] { Pipeline invalid(config); });
    Pipeline p(defaults());
    const double nan = std::numeric_limits<double>::quiet_NaN();
    rejects([&] { p.step(1, 33'333'333, {}, {}, goal, 1, false, "baseline"); });
    rejects([&] { p.step(0, 1, {}, {}, goal, 1, false, "baseline"); });
    rejects([&] { p.step(0, 0, {}, {}, {nan, 0}, 1, false, "baseline"); });
    rejects([&] { p.step(0, 0, {}, {}, goal, 1.51, false, "baseline"); });
    rejects([&] { p.step(0, 0, {}, {}, goal, 1, false, "unknown"); });
    const Ray malformed[]{{nan, 0}};
    rejects([&] { p.step(0, 0, {}, malformed, goal, 1, false, "baseline"); });

    const auto blind = p.step(0, 0, {}, {}, goal, 1, false, "baseline");
    assert(!blind.scene.estimate.localized && blind.decision == "relocalize");
    assert(blind.action == Velocity{} && blind.next.velocity == Velocity{});
    assert(!blind.event && blind.task.action == "relocalize" && blind.task.recovery_ticks == 1);
    assert(!blind.scene.stages.contains("Reasoning"));
    rejects([&] { p.step(0, 0, {}, {}, goal, 1, false, "baseline"); });

    const auto scan = walls();
    const auto moving = p.step(1, 33'333'333, {}, scan, goal, 0.8, false, "pid");
    assert(moving.scene.estimate.localized && moving.scene.estimate.nis.size() == 2);
    assert(moving.scene.world.size() == scan.size() && moving.scene.tracks.empty());
    assert(moving.route.decision == "continue" && moving.advisory == "continue");
    assert(moving.action.first > 0 && moving.action.first <= 0.8);
    assert(moving.next.mode == "legacy" && moving.next.velocity == moving.action);
    assert(moving.task.previous_action == "relocalize" && moving.task.recovery_ticks == 0);
    assert(!moving.path.empty() && moving.risk.empty());
    assert((moving.path.back() == Ray{9, 0}));
    for (auto label : {"Localization", "Tracking", "Mapping", "Forecast", "Planning",
                       "Control", "Safety", "Shadow"}) {
        const double ms = moving.scene.stages.at(label);
        assert(std::isfinite(ms) && ms >= 0);
    }

    rejects([&] { p.step(2, 66'666'666, {}, scan, goal, 1, false, "baseline"); });
    const auto done = p.step(2, 66'666'667, {}, scan, {1, 0}, 1, false, "baseline");
    assert(done.decision == "arrived" && done.action == Velocity{});
    assert(done.task.status == "success" && !done.task.next_target);
}

#if __has_include(<robotics_safety/planar.hpp>)
void supervised_detour() {
    auto config = defaults();
    config.supervised = config.agent = config.pass_memory = true;
    Pipeline p(config);
    int calls = 0;
    Policy choose = [&](const Event& e) {
        assert(e.route == "detour" && e.request == "evaluate");
        assert(e.localized && e.costs && e.costs->hold && e.waited_ticks == calls);
        return ++calls == 1 ? "hold" : "replan";
    };
    const auto scan = walls(true);
    for (int i = 0; i <= 9; ++i) {
        const auto ns = (i * 1'000'000'000LL + 15) / 30;
        const auto f = p.step(i, ns, {}, scan, goal, 1, true, "baseline", choose, "fixture");
        assert(f.scene.stages.contains("Reasoning") && f.event && f.event->policy == "fixture");
        assert(f.task.stamp_ns == ns && f.scene.tracks.size() == 1);
        assert(f.next.mode == "supervised");
        if (i < 7) {
            assert(!calls && f.scene.forecasts.empty() && f.risk.empty());
            assert(f.next.reason == "accepted" && f.next.velocity.first > 0);
            continue;
        }
        assert(f.scene.forecasts.size() == 1 && f.scene.forecasts.begin()->second.size() == 3);
        assert(f.risk.size() == 1 && f.risk.begin()->second.size() == 3);
        for (double overlap : f.risk.begin()->second) assert(overlap >= 0 && overlap <= 1);
        assert(f.box && f.route.decision == "detour" && !f.path.empty());
        assert(f.advisory == "replan");
        if (i == 7) {
            assert(calls == 1 && f.event->reason == "Policy selection");
            assert(f.decision == "hold" && f.next.velocity == Velocity{});
            assert(f.task.action == "observe");
        } else {
            assert(calls == 2 && f.event->action == "replan");
            assert(f.decision == "detour" && f.next.velocity.second > 0);
            if (i == 9) assert(f.event->reason == "Continue accepted detour");
        }
    }
    const auto lost = p.step(10, 333'333'333, {}, {}, goal, 1, true, "baseline", choose, "fixture");
    assert(calls == 2 && lost.event && lost.event->reason == "No scan returns");
    assert(lost.decision == "hold" && lost.next.velocity == Velocity{});
}
#endif
}  // namespace

int main() {
    timing_and_recovery();
#if __has_include(<robotics_safety/planar.hpp>)
    supervised_detour();
#endif
}
