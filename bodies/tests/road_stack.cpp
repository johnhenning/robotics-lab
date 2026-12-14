#include <robolab/road_stack.hpp>
#include <cassert>

using namespace robolab::road;

int main() {
    const sim::SensorRig rig(41);
    const sim::Layout city;
    const sim::Actor ego{"ego", "ego", city.start_x, city.start_y, 0., 8., 4.5, 1.85};
    auto sample = rig.capture(0, city, ego, {}, "green");
    Stack clear(city, false);
    assert(clear.step(0, sample).decision == "cruise");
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
    assert(stop.step(0, sample).decision == "stop");
    for (auto &p : sample.rgb)
        if (classify(p) == red)
            p = {};
    Stack unknown(city, false);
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
}
