#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <warehouse/pipeline.hpp>
#include <atomic>
#include <bit>
#include <cstring>
#include <memory>

namespace py = pybind11;
using namespace pybind11::literals;
using namespace warehouse;

namespace {
py::list point(Velocity xy) {
    return py::cast(Ray{xy.first, xy.second});
}

py::dict feedback(const Event& e) {
    return py::dict("previous_action"_a=e.previous_action, "previous_limit"_a=e.previous_limit,
                    "progress_m"_a=e.progress_m);
}

py::dict evidence(const Event& e) {
    auto d = py::dict("tick"_a=e.tick, "goal"_a=point(e.goal), "position"_a=point(e.position),
                      "localized"_a=e.localized, "route"_a=e.route, "hazard"_a=e.hazard,
                      "scan_count"_a=e.scan_count, "distance_m"_a=e.distance_m,
                      "waited_ticks"_a=e.waited_ticks, **feedback(e));
    if (e.costs) {
        auto costs = py::dict("replan"_a=e.costs->replan);
        if (e.costs->hold) costs["hold"] = *e.costs->hold;
        d["costs"] = costs;
    }
    return d;
}

py::dict event(const Event& e) {
    auto input = evidence(e);
    py::list tools, options;
    tools.append(py::dict("name"_a="measure_progress", "distance_m"_a=e.distance_m, **feedback(e)));
    tools.append(py::dict("name"_a="sensor_health", "localized"_a=e.localized,
                          "scan_count"_a=e.scan_count, "veto"_a=e.veto));
    tools.append(py::dict("name"_a="inspect_route", "route"_a=e.route, "hazard"_a=e.hazard,
                          "request"_a=e.request));
    if (e.costs)
        tools.append(py::dict("name"_a="blockage_lookahead", "costs"_a=input["costs"],
                              "horizon"_a=e.horizon));
    if (e.costs && e.costs->hold) {
        options.append("hold");
        options.append("replan");
    } else {
        options.append(e.action);
    }
    return py::dict("tick"_a=e.tick, "action"_a=e.action, "reason"_a=e.reason, "policy"_a=e.policy,
                    "options"_a=options, "tools"_a=tools, "feedback"_a=feedback(e), "evidence"_a=input);
}

py::dict audit(const Audit& a) {
    return py::dict("mode"_a=a.mode, "source"_a=a.source, "reason"_a=a.reason,
                    "request"_a=a.request, "velocity"_a=a.velocity, "age_ns"_a=a.age_ns,
                    "requested_mps"_a=a.requested_mps, "target_mps"_a=a.target_mps, "gap_m"_a=a.gap_m);
}

py::dict record(const Frame& f) {
    const auto& p = f.scene.estimate;
    const auto& t = f.task;
    auto task = py::dict("stamp_ns"_a=t.stamp_ns, "previous_action"_a=t.previous_action,
                         "action"_a=t.action, "target"_a=t.target, "next_target"_a=t.next_target,
                         "status"_a=t.status, "recovery_ticks"_a=t.recovery_ticks);
    auto update = py::dict("nis"_a=p.nis, "fixes"_a=p.nis.size(), "localized"_a=p.localized,
                           "planner_margin"_a=p.planner_margin);
    py::list objects;
    for (const auto& obj : f.scene.objects)
        objects.append(py::dict("identity"_a=obj.id, "xy"_a=obj.position,
                                "future"_a=py::tuple(py::cast(obj.forecast)), "moving"_a=obj.moving));
    std::vector<Ray> display;
    for (std::size_t i = 0; i < f.scene.world.size(); i += 4) {
        const auto [x,y] = f.scene.world[i];
        display.push_back({std::nearbyint(x * 1000) / 1000, std::nearbyint(y * 1000) / 1000});
    }
    py::object choice = py::none();
    if (f.event) choice = event(*f.event);
    auto path = f.path;
    for (auto& xy : path)
        for (auto& value : xy) value = std::nearbyint(value * 10000) / 10000;
    return py::dict("agent"_a=choice, "occupied"_a=f.scene.cells, "candidate"_a=path,
                    "risk"_a=f.risk, "cov"_a=p.cov, "belief_update"_a=update,
                    "advisory"_a=f.advisory, "task"_a=task, "hazard"_a=f.route.hazard,
                    "stages"_a=f.scene.stages, "ego"_a=p.mean, "sigma"_a=p.planner_margin,
                    "action"_a=point(f.action), "decision"_a=f.decision,
                    "waypoint"_a=point(f.route.waypoint), "map_change"_a=f.box,
                    "scan"_a=display, "objects"_a=objects);
}

// Protect state while another thread can run Python, including policy re-entry.
struct Busy {
    std::atomic_flag& flag;
    explicit Busy(std::atomic_flag& f) : flag(f) {
        if (flag.test_and_set()) throw std::runtime_error("Warehouse step already active");
    }
    ~Busy() { flag.clear(); }
};

struct Runner {
    Pipeline pipeline;
    std::atomic_flag busy{};
    explicit Runner(const Settings& settings) : pipeline(settings) {}

    py::dict intervene(std::optional<Velocity> manual, bool edited) {
        Busy guard(busy);
        return audit(pipeline.intervene(manual, edited));
    }

    py::tuple step(std::int64_t tick, std::int64_t ns, Ray delta, py::bytes payload,
                   Velocity goal, double cap, bool interactive, std::string controller,
                   py::object callback, std::string name) {
        Busy guard(busy);
        // Wire format from robotics_transport is packed little-endian float64 XY.
        static_assert(std::endian::native == std::endian::little && sizeof(Ray) == 16);
        const auto size = PyBytes_GET_SIZE(payload.ptr());
        if (size % 16 || size > 361 * 16) throw std::invalid_argument("Invalid warehouse scan");
        const auto* bytes = PyBytes_AS_STRING(payload.ptr());

        Policy policy;
        if (!callback.is_none()) {
            if (!PyCallable_Check(callback.ptr())) throw py::type_error("Expected callable policy");
            policy = [&callback](const Event& e) -> std::string {
                py::gil_scoped_acquire acquire;
                try {
                    auto result = callback(evidence(e), py::make_tuple("hold","replan"));
                    return PyUnicode_CheckExact(result.ptr()) ? result.cast<std::string>() : "";
                } catch (py::error_already_set& error) {
                    auto exhausted = py::module_::import("reasoning_lab.agent").attr("PolicyBudgetExhausted");
                    if (error.matches(exhausted)) throw PolicyBudgetExhausted{};
                    throw std::runtime_error("Policy failed");
                }
            };
        }
        Frame frame;
        {
            py::gil_scoped_release release;
            std::vector<Ray> scan(size / 16);
            if (size) std::memcpy(scan.data(), bytes, size);
            frame = pipeline.step(tick, ns, delta, scan, goal, cap, interactive, controller,
                                  policy, name);
        }
        return py::make_tuple(record(frame), audit(frame.next));
    }
};
} // namespace

PYBIND11_MODULE(robolab_warehouse, m) {
    py::class_<Runner>(m, "Pipeline")
        .def(py::init([](Ray initial, double length, double wall, std::string estimation,
                         std::string belief, std::string prediction, double noise, bool memory,
                         bool supervised, bool agent, int delay) {
            perception_lab::Segmenter segmenter;
            segmenter.noise_m = noise;
            return std::make_unique<Runner>(Settings{initial, length, wall, estimation, belief,
                prediction, segmenter, memory, supervised, agent, delay});
        }), "initial"_a, "length"_a, "wall"_a, "estimation"_a, "belief"_a, "prediction"_a,
            "noise"_a, "pass_memory"_a, "supervised"_a, "agent"_a, "delay"_a)
        .def("step", &Runner::step, "tick"_a, "ns"_a, "delta"_a, "payload"_a, "goal"_a, "cap"_a,
             "interactive"_a, "controller"_a, "policy"_a=py::none(), "name"_a="lookahead")
        .def("intervene", &Runner::intervene, "manual"_a, "edited"_a);
}
