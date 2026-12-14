#include <warehouse/sensing.hpp>

#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {
using XY = std::array<double, 2>;

void registration_and_map() {
    warehouse::Sensing sensing({1.085, -0.07}, 10, 2.5, "trimmed-mean", "robust", {}, "adaptive");
    std::vector<XY> scan(12, {9., 0.5});  // East wall
    scan.insert(scan.end(), 12, {0.8, -2.5});  // South wall
    scan.insert(scan.end(), {{2.025, -0.02}, {2.025, 0.}, {2.025, 0.02}});
    auto frame = sensing.step(0, {5, 5}, scan);
    assert(frame.estimate.nis.size() == 2 && frame.estimate.localized);
    const auto [x, y] = frame.estimate.mean;
    assert(x > 1. && x < 1.001 && y < 0 && y > -0.001);
    assert(frame.world.size() == scan.size());
    for (std::size_t i = 0; i < scan.size(); ++i) {
        assert(frame.world[i][0] == scan[i][0] + x);
        assert(frame.world[i][1] == scan[i][1] + y);
    }
    assert(frame.tracks.size() == 1 && frame.tracks[0].hits == 3);
    assert(frame.objects.size() == 1 && !frame.objects[0].moving);
    assert(frame.cells.size() == 1);
    assert((frame.cells[0] == std::array{3.1, 0., 0.73}));
    for (const auto* name : {"Localization", "Tracking", "Mapping", "Forecast"})
        assert(std::isfinite(frame.stages.at(name)) && frame.stages.at(name) >= 0);

    // An empty sweep decays the grid, advances odometry and publishes no tracks.
    const auto blank = sensing.step(33'333'333, {0.01, 0.0}, {});
    assert(blank.tracks.empty() && blank.objects.empty() && blank.forecasts.empty());
    assert(blank.estimate.mean[0] == x + 0.01 && blank.estimate.nis.empty());
    assert(blank.cells.size() == 1 && blank.cells.front()[2] == 0.72);
    assert(blank.estimate.planner_margin > frame.estimate.planner_margin);
}

void history_and_gaps() {
    constexpr std::array horizons{0.25, 0.5, 1.0};
    for (auto method : {"adaptive", "linear", "quadratic"}) {
        warehouse::Sensing sensing({1, 0}, 10, 2.5, "median", "gaussian", {}, method);
        prediction_lab::Forecaster predictor(method);
        std::vector<prediction_lab::Observation> history;
        for (int i = 0; i < 35; ++i) {
            const auto ns = static_cast<std::int64_t>(i) * 33'333'333;
            if (i == 24) {
                assert(sensing.step(ns, {}, {}).forecasts.empty());
                history.clear();
                continue;
            }
            const double x = 2.0 + 0.01 * i + 0.0001 * i * i;
            std::vector<XY> scan{{x, -0.05}, {x, 0}, {x, 0.05}};
            const auto scene = sensing.step(ns, {}, scan);
            assert(scene.tracks.size() == 1 && scene.objects.size() == 1);
            const auto& object = scene.objects[0];
            assert(object.id == 1 && object.position.first == 1. + x);
            assert(object.moving == (i != 0));
            history.push_back({ns, {1. + x, 0.}});
            if (history.size() > 18) history.erase(history.begin());
            if (history.size() < 8) {
                assert(scene.forecasts.empty() && object.forecast.empty());
                continue;
            }
            const auto expected = predictor.predict(history, horizons);
            const auto& path = scene.forecasts.at(object.id);
            assert(path.size() == 3 && object.forecast.size() == path.size());
            for (std::size_t j = 0; j < path.size(); ++j) {
                assert(path[j].target_ns == expected[j].target_ns);
                assert(path[j].position == expected[j].position);
                assert(path[j].sigma_m == expected[j].sigma_m);
                assert(object.forecast[j].first == path[j].position[0]);
                assert(object.forecast[j].second == path[j].position[1]);
            }
        }
    }
}

void bad_scan() {
    warehouse::Sensing sensing({1, 0}, 10, 2.5, "median", "gaussian", {}, "adaptive");
    std::vector<XY> bad{{std::numeric_limits<double>::quiet_NaN(), 0.}};
    try {
        sensing.step(0, {}, bad);
        assert(false);
    } catch (const std::invalid_argument&) {}
    auto first = sensing.step(0, {}, {});
    assert(!first.estimate.localized && first.world.empty());
}
}  // namespace

int main() {
    registration_and_map();
    history_and_gaps();
    bad_scan();
}
