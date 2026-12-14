#include <robolab/road_stack.hpp>
#include <cassert>
#include <limits>

using namespace robolab::road;

// Close the loop through real physics, using truth only for the sensor rig
// and after-the-fact assertions. These stops are reachable from the launch pose.
void check_stop(const std::string &mode, double x) {
    sim::Episode scene(mode, 41, "normal", "busy");
    sim::SensorRig rig(41);
    Stack driver(scene.layout(), false);
    driver.constrain({false, 0., x, true});
    for (int i = 0; i <= 300; ++i) {
        const auto f = scene.step_with([&](int tick, const auto &car, auto traffic, auto light) {
            return driver.step(tick, rig.capture(tick, scene.layout(), car, traffic, light));
        });
        assert(f.done.empty() && f.clearance > 0.);
        assert(f.decision != "change lane" && f.decision != "pass");
        assert(f.accel >= -6. && f.ego.x < x + .1);
        if (i >= 270) {
            assert(f.ego.speed < .05 && std::abs(f.ego.x - x) < .1);
            assert(f.target_speed == 0.);
        }
    }
}

int main() {
    const sim::SensorRig rig(41);
    const sim::Layout city;
    const sim::Actor ego{"ego", "ego", city.start_x, city.start_y, 0., 8., 4.5, 1.85};
    auto sample = rig.capture(0, city, ego, {}, "green");
    Stack clear(city, false);
    assert(clear.step(0, sample).decision == "cruise");
    Stack controlled(city, false);
    controlled.constrain({false, 4., {}, false});
    const auto capped = controlled.step(0, sample);
    assert(capped.target == 4. && capped.accel < 0.);
    for (double speed : {-1., .5, 25.1, std::numeric_limits<double>::quiet_NaN()}) {
        try {
            controlled.constrain({false, speed, {}, false});
            assert(false);
        } catch (const std::invalid_argument &) {}
    }
    try {
        controlled.constrain({false, 0., std::numeric_limits<double>::infinity(), false});
        assert(false);
    } catch (const std::invalid_argument &) {}
    assert(controlled.step(1, sample).target == 4.); // Rejected updates leave prior limits intact.
    controlled.constrain({true, 0., {}, false});
    const auto held = controlled.step(2, sample);
    assert(held.target == 0. && held.accel == -6. && held.path.size() == 1);
    controlled.constrain();
    assert(controlled.step(3, sample).target == 9.);
    // Repaint only the two camera pixels. No world or event schedule
    // is bound to the estimator or supplied to the traffic-light reader.
    int changed = 0;
    for (auto &p : sample.rgb)
        if (classify(p) == green) {
            p = {245, 46, 40};
            ++changed;
        }
    assert(changed > 0);
    Stack stop(city, false);
    stop.constrain({false, 25., 10., true});
    assert(stop.step(0, sample).decision == "stop");
    for (auto &p : sample.rgb)
        if (classify(p) == red)
            p = {};
    Stack unknown(city, false);
    unknown.constrain({true, 1., {}, false});
    assert(unknown.step(0, sample).decision == "stop");
    assert(unknown.report().override == "signal unknown");

    const std::array objects{sim::Actor{"visible", "truck", -24., ego.y, 0., 0., 8., 2.3},
                             sim::Actor{"behind", "person", -16., ego.y, 0., 0., .56, .56}};
    auto occluded = rig.capture(0, city, ego, objects, "green");
    auto single = rig.capture(0, city, ego, std::span(objects).first(1), "green");
    assert(single.ranges == occluded.ranges && single.rgb == occluded.rgb);
    Stack a(city, false), b(city, false);
    auto ca = a.step(0, single);
    auto cb = b.step(0, occluded);
    assert(ca.decision == cb.decision && ca.path == cb.path);
    assert(a.report().tracks.size() == 1 && b.report().tracks.size() == 1);
    assert(b.report().tracks.front().kind == "truck");
    for (bool camera : {false, true}) {
        auto lost = single;
        if (camera)
            lost.rgb.clear();
        else {
            lost.ranges.clear();
            lost.reflectors.clear();
        }
        Stack disabled(city, false);
        disabled.constrain({true, 5., -9., true});
        auto fallback = disabled.step(0, lost);
        assert(fallback.accel < 0 && fallback.target == 0);
        assert(disabled.report().tracks.empty());
        assert(disabled.report().override == "sensor outage");
    }

    Tracker tracker;
    Track last{};
    for (int i = 0; i < 12; ++i) {
        auto tracks = tracker.update(i * 1'000'000'000LL / 30, {{{i / 3., 0.}, "car", .01}});
        assert(tracks.size() == 1 && tracks[0].id == "1");
        last = tracks.front();
    }
    assert(last.velocity[0] > 9 && last.future[1][0] > last.xy[0] + 8);
    auto coast = tracker.update(400'000'000, {}).at(0);
    assert(coast.age > 0 && coast.sigma > last.sigma && coast.xy[0] > last.xy[0]);
    assert(tracker.update(700'000'000, {}).empty());

    // Renaming a scenario cannot reveal an upcoming incident or influence
    // the choice of lane. Replay identical packets under both labels.
    sim::Episode highway("highway", 42, "normal", "busy");
    auto alias = highway.layout();
    alias.scenario = "braking";
    Stack original(highway.layout(), false), renamed(alias, false);
    bool changed_lane = false;
    for (int i = 0; i < 360; ++i) {
        auto frame = highway.step_with([&](int tick, const auto &car, auto traffic, auto light) {
            auto s = rig.capture(tick, highway.layout(), car, traffic, light);
            auto x = original.step(tick, s);
            auto y = renamed.step(tick, s);
            assert(x.decision == y.decision && x.path == y.path && x.accel == y.accel &&
                   x.steering == y.steering);
            changed_lane |= x.decision == "change lane";
            return x;
        });
        if (!frame.done.empty())
            break;
    }
    assert(changed_lane);
    check_stop("city", -19.);
    check_stop("random", -15.);
    check_stop("highway", 70.);
}
