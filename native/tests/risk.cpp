#include <warehouse/risk.hpp>

#include <cassert>
#include <cmath>
#include <limits>

int main() {
    warehouse::Scene scene{};
    scene.estimate.mean = {1., -0.25};
    scene.estimate.planner_margin = 0.08;
    const std::pair<double, double> velocity{0.5, -0.25};
    assert(warehouse::risks(scene, velocity).empty());

    // Oracle: prediction_lab.risk.trajectory_risk, one unit-weight path,
    // constant ego velocity, combined radius 0.47 m and ego sigma 0.04 m.
    constexpr auto origin = 1'000'000'000;
    auto& path = scene.forecasts[42];
    path = {{origin, origin + 250'000'000, {1.125, -0.3125}, 0.25},
            {origin, origin + 500'000'000, {1.6, -0.30}, 0.15},
            {origin, origin + 1'000'000'000, {2., -0.40}, 0.36}};
    auto values = warehouse::risks(scene, velocity).at("42");
    assert(values.size() == 3);
    assert(std::abs(values[0] - 0.8214861203347238) < 1e-14);
    assert(std::abs(values[1] - 0.7013946748081904) < 1e-14);
    assert(std::abs(values[2] - 0.2976257386077916) < 1e-14);

    // Test the wide-disc branch, far tails and tiny discs at zero ego noise.
    scene.estimate.planner_margin = 0;
    path[0].position[0] = 1.6;
    path[0].sigma_m = 0.01;
    path[1].sigma_m = 0.03;
    path[2].sigma_m = 0.04;
    scene.forecasts[9] = {{origin, origin + 250'000'000, {5., 1.}, 0.01},
                          {origin, origin + 500'000'000, {1.6, -0.30}, 0.005},
                          {origin, origin + 1'000'000'000, {2., -0.40}, 1e7}};
    const auto results = warehouse::risks(scene, velocity);
    assert(results.size() == 2);
    assert(std::abs(results.at("42")[0] - 0.30482157592123843) < 1e-14);
    assert(std::abs(results.at("42")[1] - 0.9998916295344799) < 1e-14);
    assert(std::abs(results.at("42")[2] - 0.14953312908159222) < 1e-14);
    assert(results.at("9")[0] == 0 && results.at("9")[1] == 1);
    assert(std::abs(results.at("9")[2] - 1.1044999999999985e-15) < 1e-28);

    auto rejects = [&] {
        try {
            warehouse::risks(scene, velocity);
            assert(false);
        } catch (const std::invalid_argument&) {}
    };
    ++path[1].origin_ns;
    rejects();
    --path[1].origin_ns;
    path[2].sigma_m = std::numeric_limits<double>::quiet_NaN();
    rejects();
    path.clear();
    rejects();
}
