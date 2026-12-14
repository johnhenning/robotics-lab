#pragma once

#include <mutex>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <robolab/road_stack.hpp>

namespace robolab {
namespace py = pybind11;
using namespace pybind11::literals;

// Only complete snapshots leave the native runner. Evaluation truth is
// serialized after planning and never passed through the stack interface.
class Driving {
    road::sim::Episode episode_;
    road::sim::SensorRig rig_;
    road::Stack stack_;
    std::string sensing_;
    road::sim::Sensors sample_;
    std::mutex mutex_;

    static py::dict actor(const road::sim::Actor &a) {
        return py::dict("id"_a = a.id, "kind"_a = a.kind, "x"_a = a.x, "y"_a = a.y, "yaw"_a = a.yaw,
                        "speed"_a = a.speed, "length"_a = a.length, "width"_a = a.width);
    }

    // Preserve small signal lamps when reducing a full panorama to 128x24.
    // This preview is never used as an algorithm input.
    py::bytes preview() const {
        std::string data;
        if (!sample_.rgb.empty()) {
            data.reserve(128 * 24 * 3);
            for (int y = 0; y < road::rows; y += 2) {
                for (int x = 0; x < road::columns; x += 4) {
                    int best = -1;
                    road::RGB selected{};
                    for (int k = 0; k < 8; ++k) {
                        const auto &p = sample_.rgb[(y + k / 4) * road::columns + x + k % 4];
                        int saturation = *std::max_element(p.begin(), p.end()) -
                                         *std::min_element(p.begin(), p.end());
                        if (road::classify(p) >= road::red)
                            saturation += 256;
                        if (saturation > best) {
                            selected = p;
                            best = saturation;
                        }
                    }
                    for (int c : selected)
                        data.push_back(static_cast<char>(c));
                }
            }
        }
        return py::bytes(data);
    }

    py::dict measurements() const {
        const auto &report = stack_.report();
        const auto &p = report.pose;
        py::list tracks;
        for (const auto &t : report.tracks)
            tracks.append(py::dict("id"_a = t.id, "kind"_a = t.kind, "x"_a = t.xy[0],
                                   "y"_a = t.xy[1], "vx"_a = t.velocity[0], "vy"_a = t.velocity[1],
                                   "sigma"_a = t.sigma, "age"_a = t.age, "future"_a = t.future));
        const auto &scan = report.vision.scan;
        std::vector<road::Point> thumbnail;
        for (std::size_t i = 0; i < scan.size(); i += (scan.size() + 119) / 120) {
            thumbnail.push_back(
                {std::round(scan[i][0] * 100) / 100, std::round(scan[i][1] * 100) / 100});
        }
        return py::dict(
            "image"_a = preview(), "scan"_a = thumbnail, "pose"_a = std::array{p.x, p.y, p.yaw},
            "speed"_a = p.speed, "sigma"_a = p.sigma, "fixes"_a = p.fixes, "nis"_a = p.nis,
            "signal"_a = report.vision.signal, "tracks"_a = tracks, "risk"_a = report.risk,
            "override"_a = report.override, "detections"_a = report.vision.detections.size(),
            "lidar_hits"_a = report.vision.hits);
    }

  public:
    Driving(const std::string &mode, int seed, const std::string &profile,
            const std::string &density, const std::string &sensing)
        : episode_(mode, seed, profile, density), rig_(seed),
          stack_(episode_.layout(), profile == "cautious"), sensing_(sensing) {
        if (sensing != "fusion" && sensing != "oracle" && sensing != "camera-off" &&
            sensing != "lidar-off")
            throw std::invalid_argument("Unknown road sensing mode");
    }

    void constrain(bool hold = false, double speed = 0., std::optional<double> stop_x = {},
                   bool keep_lane = false) {
        std::unique_lock lock(mutex_, std::try_to_lock);
        if (!lock.owns_lock())
            throw std::runtime_error("Concurrent driving step");
        if (sensing_ == "oracle" && (hold || speed != 0. || stop_x || keep_lane))
            throw std::invalid_argument("Driving constraints require sensor estimates");
        stack_.constrain({hold, speed, stop_x, keep_lane});
    }

    py::dict step() {
        std::unique_lock lock(mutex_, std::try_to_lock);
        if (!lock.owns_lock())
            throw std::runtime_error("Concurrent driving step");
        const auto &map = episode_.layout();
        auto f = [&] {
            py::gil_scoped_release release;
            if (sensing_ == "oracle")
                return episode_.step();
            return episode_.step_with([&](int tick, const road::sim::Actor &ego,
                                          std::span<const road::sim::Actor> actors,
                                          std::string_view light) {
                sample_ = rig_.capture(tick, map, ego, actors, light);
                if (sensing_ == "camera-off")
                    sample_.rgb.clear();
                if (sensing_ == "lidar-off") {
                    sample_.ranges.clear();
                    sample_.reflectors.clear();
                }
                return stack_.step(tick, sample_);
            });
        }();
        py::list traffic;
        for (const auto &a : f.actors)
            traffic.append(actor(a));
        auto layout = py::dict("scenario"_a = map.scenario, "junction"_a = map.junction,
                               "offset"_a = map.offset, "lane"_a = map.lane, "lanes"_a = map.lanes,
                               "ramp_start"_a = map.ramp_start, "ramp_end"_a = map.ramp_end,
                               "start_x"_a = map.start_x, "start_y"_a = map.start_y);
        auto road = py::dict("ego"_a = actor(f.ego), "actors"_a = traffic, "signal"_a = f.signal,
                             "goal_x"_a = f.goal_x, "path"_a = f.path, "accel"_a = f.accel,
                             "steering"_a = f.steering, "target_speed"_a = f.target_speed,
                             "layout"_a = layout, "sensing"_a = sensing_);
        if (sensing_ != "oracle")
            road["sensor"] = measurements();
        return py::dict("road"_a = road, "decision"_a = f.decision, "tick"_a = f.tick,
                        "clearance"_a = f.clearance, "done"_a = f.done,
                        "stamp_ns"_a = f.tick * 1'000'000'000LL / 30);
    }
};
} // namespace robolab
