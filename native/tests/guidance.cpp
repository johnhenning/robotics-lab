#include <warehouse/guidance.hpp>

#include <cassert>
#include <limits>
#include <vector>

namespace {
using perception_lab::Point;
using perception_lab::Track;
using Object = motion_planning_lab::Track;

struct Crossing {
    warehouse::Guidance guidance{false};
    std::vector<Point> scan = std::vector<Point>(120, {2, 1});
    std::vector<Object> objects{{1, {0, 1}, {{0, 0}}, true}};
    std::vector<Track> tracks{{1, 0, {0, 1}, Point{0, -1}, 0.1, 2}};

    auto step(double x = 0, bool interactive = true, double margin = 0) {
        return guidance.plan({x, 0}, {8, 0}, objects, margin, tracks, scan, interactive, 1);
    }
};

void confirmation_and_memory() {
    Crossing c;
    assert(c.step(0, false).decision == "yield");
    assert(c.step().decision == "yield");
    c.objects[0].id = 2;
    c.tracks[0].track_id = 2;
    assert(c.step().decision == "yield");  // Must confirm the same hazard.
    const auto first = c.step();
    assert(first.decision == "clear_lane" && first.hazard == 2 && first.waypoint.first == 1);

    // A better opposing clearance doesn't override an ongoing viable escape.
    c.tracks[0].position[0] = 0.1;
    assert(c.step().waypoint.first == 1);
    c.scan[0] = {0.5, 0};
    assert(c.step().waypoint.first == -1);
    c.scan[1] = {-0.5, 0};
    assert(c.step().decision == "yield");
    c.scan.resize(119);
    c.scan[0] = c.scan[1] = {2, 1};
    assert(c.step().decision == "yield");
    c.scan.push_back({2, 1});
    assert(c.step().waypoint.first == -1);
    c.tracks.clear();
    assert(c.step(-0.71).decision == "clear_lane");
    assert(c.step(-0.72).decision == "yield");
    c.tracks.push_back({2, 0, {0, 1}, Point{0, -1}, 0.1, 2});
    assert(c.step().decision == "yield");
    assert(c.step().decision == "clear_lane");
    c.objects.clear();
    assert(c.step().decision == "continue");
    c.objects.push_back({2, {0, 1}, {{0, 0}}, true});
    assert(c.step().decision == "yield");
}

void projection_and_visibility() {
    Crossing c;
    c.tracks[0].position = {0, 2.1}; // Beyond the 1.5 s horizon.
    assert(c.step().decision == "yield" && c.step().decision == "yield");
    c.tracks[0].position = {0, 0.6};
    c.tracks[0].velocity = Point{0, -0.19};
    assert(c.step().decision == "yield" && c.step().decision == "yield");
    c.tracks[0].position = {0, 1};
    c.tracks[0].velocity = Point{0, -1};
    assert(c.step().decision == "yield");
    assert(c.step(0, true, 0.18).decision == "yield"); // Both escapes too close.
    // A second track blocks positive X, despite the primary hazard's symmetry.
    c.tracks.push_back({3, 0, {1, 0}, Point{-0.5, 0}, 0.1, 2});
    assert(c.step().waypoint.first == -1);
    c.tracks.push_back({4, 0, {-1, 0}, Point{0.5, 0}, 0.1, 2});
    assert(c.step().decision == "yield");
}

void static_routes() {
    warehouse::Guidance g(true);
    const Object pallet[]{{9, {3, 0}, {{3, 0}}, false}};
    const auto route = g.plan({1, 0}, {9, 0}, pallet, 0, {}, {}, true, 1);
    assert(route.decision == "detour" && g.box() == pallet[0].position);
    assert(g.plan({5, 0}, {9, 0}, {}, 0, {}, {}, true, 1).decision == "continue");
    assert(g.plan({4.3, 0}, {9, 0}, {}, 0, {}, {}, true, 1).decision == "continue");
    assert(g.plan({9, 0}, {9, 0}, {}, 0, {}, {}, true, 1).decision == "arrived");
}

void near_returns() {
    const Point edge[]{{0.28 + 0.1, 0.269}};
    assert(warehouse::brake({1, 0}, edge));
    assert(!warehouse::brake({0.9, 0}, edge));
    assert(!warehouse::brake({-1, 0}, edge));
    assert(!warehouse::brake({0, 0}, edge));
    const Point side[]{{0.1, 0.27}, {0, 0}, {-0.1, 0}};
    assert(!warehouse::brake({1, 0}, side));
    assert(warehouse::brake({0, 1}, side));
    assert(!warehouse::brake({1, -1}, {}));
    Crossing c;
    c.scan[0][1] = std::numeric_limits<double>::quiet_NaN();
    try {
        c.step();
        assert(false);
    } catch (const std::invalid_argument&) {}
}
}  // namespace

int main() {
    confirmation_and_memory();
    projection_and_visibility();
    static_routes();
    near_returns();
}
