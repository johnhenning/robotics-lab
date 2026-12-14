#pragma once

#include <mutex>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <robotics_sim/driving.hpp>

namespace robolab {
namespace py = pybind11;
using namespace pybind11::literals;

// Only completed snapshots cross the language boundary. Each episode owns all
// traffic, controller and integration state, including its random stream.
class Driving {
    robotics_sim::driving::Episode episode;
    std::mutex mutex;

    static py::dict actor(const robotics_sim::driving::Actor &a) {
        return py::dict("id"_a = a.id, "kind"_a = a.kind, "x"_a = a.x, "y"_a = a.y,
                        "yaw"_a = a.yaw, "speed"_a = a.speed, "length"_a = a.length,
                        "width"_a = a.width);
    }

  public:
    Driving(const std::string &mode, int seed, const std::string &profile, const std::string &density)
        : episode(mode, seed, profile, density) {}

    py::dict step() {
        auto f = [&] {
            py::gil_scoped_release release;
            std::unique_lock lock(mutex, std::try_to_lock);
            if (!lock.owns_lock())
                throw std::runtime_error("Concurrent driving step");
            return episode.step();
        }();
        py::list traffic;
        for (const auto &a : f.actors)
            traffic.append(actor(a));
        auto road = py::dict("ego"_a = actor(f.ego), "actors"_a = traffic, "signal"_a = f.signal,
                             "goal_x"_a = f.goal_x, "path"_a = f.path, "accel"_a = f.accel,
                             "steering"_a = f.steering, "target_speed"_a = f.target_speed);
        return py::dict("road"_a = road, "decision"_a = f.decision, "tick"_a = f.tick,
                        "clearance"_a = f.clearance, "done"_a = f.done);
    }
};
} // namespace robolab
