#pragma once

#include <motion_planning_lab/route.hpp>
#include <perception_lab/occupancy.hpp>
#include <perception_lab/tracking.hpp>
#include <prediction_lab/forecaster.hpp>
#include <robotics_belief/planar.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace warehouse {

struct Scene {
    robotics_belief::Estimate estimate;
    std::vector<perception_lab::Track> tracks;
    std::vector<motion_planning_lab::Track> objects;
    std::map<std::int64_t, std::vector<prediction_lab::Forecast>> forecasts;
    std::vector<std::array<double, 3>> cells;
    std::vector<std::array<double, 2>> world;
    std::map<std::string, double> stages;
};

// One instance per simulated episode. Local returns and odometry are aligned
// with world XY axes in metres. Only sensor observations enter this pipeline.
class Sensing {
    using XY = std::array<double, 2>;
    using Clock = std::chrono::steady_clock;

    double length_, wall_;
    robotics_belief::PlanarFilter filter_;
    perception_lab::ScanTracker tracker_;
    perception_lab::OccupancyGrid grid_;
    prediction_lab::Forecaster predictor_;
    std::map<perception_lab::Id, std::vector<prediction_lab::Observation>> history_;

    // Match round(x, 2), including binary values just to one side of a
    // decimal half-tie that multiplication by 100 rounds onto the tie.
    static double hundredths(double x) {
        const double scaled = x * 100;
        const double nearest = std::nearbyint(scaled);
        if (std::abs(scaled - nearest) == 0.5) {
            const double error = std::fma(x, 100., -scaled);
            if (error < 0) return std::floor(scaled) / 100;
            if (error > 0) return std::ceil(scaled) / 100;
        }
        return nearest / 100;
    }

    void forecast(std::int64_t ns, Scene& scene) {
        // A missing frame at 30 Hz breaks the velocity history, even if the
        // tracker still associates the next observation with the same ID.
        std::erase_if(history_, [ns](const auto& entry) {
            return ns - entry.second.back().stamp_ns > 40'000'000;
        });
        constexpr std::array horizons{0.25, 0.5, 1.0};
        scene.objects.reserve(scene.tracks.size());
        for (const auto& track : scene.tracks) {
            const auto id = static_cast<std::int64_t>(track.track_id);
            auto& h = history_[track.track_id];
            if (h.size() == 18) h.erase(h.begin());
            h.push_back({ns, track.position});
            const auto& v = track.velocity;
            const bool moving = v && std::hypot((*v)[0], (*v)[1]) > 0.19;
            motion_planning_lab::Track object{id, {track.position[0], track.position[1]}, {}, moving};
            if (h.size() >= 8) {
                auto path = predictor_.predict(h, horizons);
                object.forecast.reserve(path.size());
                for (const auto& f : path)
                    object.forecast.emplace_back(f.position[0], f.position[1]);
                scene.forecasts.emplace(id, std::move(path));
            }
            scene.objects.push_back(std::move(object));
        }
    }

public:
    Sensing(XY initial, double length, double wall, std::string_view estimation,
            std::string_view belief, perception_lab::Segmenter segmenter, std::string_view prediction)
        : length_(length), wall_(wall),
          filter_(initial, 0.12 * 0.12, length, wall, estimation, belief),
          tracker_(segmenter), predictor_(prediction) {}

    Scene step(std::int64_t ns, XY delta, std::span<const XY> scan) {
        Scene scene{};
        auto start = Clock::now();
        auto mark = [&](const char* name) {
            const auto now = Clock::now();
            scene.stages.emplace(name, std::chrono::duration<double, std::milli>(now - start).count());
            start = now;
        };
        scene.estimate = filter_.step(ns, delta, scan);
        const auto [x, y] = scene.estimate.mean;
        mark("Localization");

        // Keep all rays for mapping but exclude prior walls from tracking.
        scene.world.reserve(scan.size());
        std::vector<XY> inside;
        inside.reserve(scan.size());
        for (const auto& hit : scan) {
            const XY world{x + hit[0], y + hit[1]};
            scene.world.push_back(world);
            if (world[0] > 0.06 && world[0] < length_ - 0.06 && std::abs(world[1]) < wall_ - 0.06)
                inside.push_back(hit);
        }
        scene.tracks = tracker_.update(ns, inside, {x, y, 0.}, ns);
        mark("Tracking");

        grid_.update({x, y}, scene.world);
        for (const auto& [u, v, p] : grid_.occupied()) {
            if (u > 0.15 && u < length_ - 0.15 && std::abs(v) < wall_ - 0.15)
                scene.cells.push_back({hundredths(u), hundredths(v), hundredths(p)});
        }
        mark("Mapping");
        forecast(ns, scene);
        mark("Forecast");
        return scene;
    }
};

}  // namespace warehouse
