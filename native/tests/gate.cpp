#include <warehouse/gate.hpp>

#include <cassert>
#include <limits>
#include <numbers>

namespace {
using warehouse::Gate;
using warehouse::Ray;
using warehouse::Velocity;

constexpr Velocity forward{0.6, 0}, side{0, -0.6}, stop{};
constexpr std::int64_t dt = 33'333'333;

template <typename F>
void rejects(F operation) {
    try {
        operation();
        assert(false);
    } catch (const std::invalid_argument&) {
    }
}

void legacy() {
    rejects([] { Gate(-1, false); });
    rejects([] { Gate(541, false); });
    Gate gate(1, false);
    const auto& a = gate.pending();
    assert(a.source == "initial" && a.mode == "legacy" && a.velocity == stop);
    gate.intervene(side, false);
    assert(a.source == "initial" && a.velocity == stop);
    gate.enqueue(0, forward, {}, false);
    assert(a.request == stop && a.age_ns == 0);
    gate.intervene(side, true);
    assert(a.source == "manual" && a.velocity == side && a.reason == "legacy");
    // Legacy bypasses filtering, preserving delayed motion across overrides.
    gate.enqueue(dt, stop, {}, true);
    assert(a.source == "controller" && a.request == forward && a.age_ns == dt);
    assert(a.velocity == forward && a.target_mps == a.requested_mps);
    rejects([&] { gate.intervene(Velocity{1.1, 1.1}, false); });
    rejects([&] { gate.intervene(Velocity{0, std::numeric_limits<double>::infinity()}, false); });
    assert(a.source == "controller" && a.velocity == forward);
}

#if __has_include(<robotics_safety/planar.hpp>)
std::vector<Ray> clear_scan() {
    std::vector<Ray> scan;
    for (int i = 0; i <= 360; ++i) {
        const double angle = i * std::numbers::pi / 180;
        scan.push_back({3 * std::cos(angle), 3 * std::sin(angle)});
    }
    return scan;
}

void delayed() {
    Gate gate(1, true);
    const auto& a = gate.pending();
    auto scan = clear_scan();
    assert(a.mode == "supervised" && a.source == "initial" && a.reason == "stationary");
    gate.enqueue(0, forward, scan, false);
    assert(a.request == stop && a.velocity == stop && a.age_ns == 0);
    // A delayed command is checked against the latest scan.
    gate.enqueue(dt, forward, {}, false);
    assert(a.request == forward && a.velocity == stop && a.age_ns == dt);
    assert(a.reason == "invalid-range" && !a.gap_m);
    scan.front() = {0.28, 0};
    gate.enqueue(2 * dt, forward, scan, false);
    assert(a.reason == "clearance" && a.velocity == stop);
    scan.front() = {0.45, 0};
    gate.enqueue(3 * dt, forward, scan, false);
    assert(a.reason == "braking" && a.gap_m && std::abs(*a.gap_m - 0.21) < 1e-12);
    assert(a.target_mps > 0 && a.target_mps < 0.6);
    assert(a.velocity.first == a.target_mps && a.velocity.second == 0);
    scan = clear_scan();
    gate.enqueue(3 * dt + 100'000'000, forward, scan, false);
    assert(a.reason == "accepted" && a.age_ns == 100'000'000 && a.velocity == forward);
    gate.enqueue(3 * dt + 200'000'001, forward, scan, false);
    assert(a.reason == "invalid-age" && a.age_ns == 100'000'001 && a.velocity == stop);
}

void overrides() {
    const auto scan = clear_scan();
    for (bool veto : {false, true}) {
        Gate gate(2, true);
        const auto& a = gate.pending();
        gate.enqueue(0, forward, scan, false);
        gate.enqueue(dt, forward, scan, false);
        gate.enqueue(2 * dt, forward, scan, veto);
        assert(a.request == forward && a.age_ns == 2 * dt);
        assert(a.reason == (veto ? "veto" : "accepted"));
        assert(a.velocity == (veto ? stop : forward));
        // Manual input supersedes a planner veto, but still uses the scan.
        gate.intervene(side, false);
        assert(a.source == "manual" && a.request == side && a.age_ns == 0);
        assert(a.reason == "accepted" && a.velocity == side);
        for (int tick : {3, 4}) {
            gate.enqueue(tick * dt, forward, scan, false);
            assert(a.source == "controller" && a.request == stop && a.velocity == stop);
        }
        gate.enqueue(5 * dt, forward, {}, veto);
        gate.intervene(side, false);
        assert(a.reason == "invalid-range" && a.velocity == stop);
    }
}

void purge() {
    const auto scan = clear_scan();
    for (bool edited : {false, true}) {
        Gate gate(1, true);
        const auto& a = gate.pending();
        gate.enqueue(0, forward, scan, false);
        gate.enqueue(dt, forward, scan, !edited);
        if (edited) gate.intervene({}, true);
        assert(a.reason == (edited ? "scene-edit" : "veto"));
        assert(a.request == forward && a.velocity == stop && !a.gap_m);
        gate.enqueue(2 * dt, side, scan, false);
        assert(a.request == stop && a.reason == "stationary");
        gate.enqueue(3 * dt, side, scan, false);
        assert(a.velocity == side);
        gate.intervene(forward, true);
        gate.intervene(forward, false);  // Cannot resume from an invalidated scan.
        assert(a.source == "manual" && a.reason == "scene-edit" && a.velocity == stop);
        gate.enqueue(4 * dt, forward, scan, false);
        assert(a.request == stop && a.velocity == stop);
    }
}
#endif
}  // namespace

int main() {
    legacy();
#if __has_include(<robotics_safety/planar.hpp>)
    delayed();
    overrides();
    purge();
#else
    try {
        Gate(0, true);
        assert(false);
    } catch (const std::runtime_error&) {
    }
#endif
}
