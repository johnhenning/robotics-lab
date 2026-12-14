#include <warehouse/candidate.hpp>

#include <cassert>
#include <limits>

int main() {
    using warehouse::candidate;
    using XY = std::pair<double, double>;
    using Path = std::vector<std::array<double, 2>>;
    const XY a{1.1, 0}, b{3.5, 0};
    assert((candidate(a, a, {}, 0.08, false) == Path{{1.1, 0}}));
    assert((candidate(a, {1.12, 0.02}, {}, 0.08, true) == Path{{1.1, 0}, {1.12, 0.02}}));
    assert(candidate(a, {9, 2.4}, {}, 0.08, false).empty());
    assert(candidate(a, b, {{1.1, 0, 1}}, 0.08, false).empty());
    assert(candidate(a, b, {{3.5, 0, 0}}, 0.08, false).empty());

    // Exact motion_planning_lab.astar response, including symmetric path tie break
    // and multiplication before translation for the cell centers.
    const Path expected{
        {1.1, 0}, {1.3, -0.19999999999999973}, {1.3, -0.3999999999999999},
        {1.5, -0.5999999999999999}, {1.7000000000000002, -0.5999999999999999},
        {1.9000000000000001, -0.5999999999999999}, {2.1, -0.5999999999999999},
        {2.3000000000000003, -0.5999999999999999}, {2.5, -0.5999999999999999},
        {2.7, -0.5999999999999999}, {2.9000000000000004, -0.3999999999999999},
        {3.1, -0.19999999999999973}, {3.3000000000000003, 0}, {3.5, 0}};
    assert(candidate(a, b, {{2.1, 0, 0.8}}, 0.08, false) == expected);
    assert(candidate(a, b, {{2.1, 0, 0.8}}, 0.08, true).empty());

    for (auto [dx, dy] : {XY{1, 0}, XY{-1, 0}, XY{0, 1}, XY{0, -1}}) {
        const XY start{5.1 - 1.2 * dx, -1.2 * dy};
        const XY goal{5.1 + 0.8 * dx, 0.8 * dy};
        assert(!candidate(start, goal, {{5.1, 0, 0.8}}, 0.08, false).empty());
        assert(candidate(start, goal, {{5.1, 0, 0.8}}, 0.08, true).empty());
    }

    std::vector<std::array<double, 3>> wall;
    for (int i = -12; i <= 12; ++i)
        if (std::abs(i) >= 4) wall.push_back({2.1, i * 0.2, 0.8});
    assert(!candidate(a, b, wall, 0.08, false).empty());
    assert(candidate(a, b, wall, 0.6, false).empty());
    assert(!candidate(a, b, {{1e200, -1e200, 0.2}}, 0.08, true).empty());
    for (double p : {-0.1, 1.1, std::numeric_limits<double>::quiet_NaN()}) {
        try {
            candidate(a, b, {{2.1, 0, p}}, 0.08, true);
            assert(false);
        } catch (const std::invalid_argument&) {}
    }
}
