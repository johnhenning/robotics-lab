#include <mutex>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <robolab/body.hpp>

namespace py = pybind11;
using namespace pybind11::literals;
using Array = py::array_t<double, py::array::c_style | py::array::forcecast>;

namespace {
// Take a private snapshot of a trusted, locally initialized Gymnasium asset.
// No raw addresses, caller-supplied model blobs or borrowed simulation state.
struct ArticulatedRunner {
    std::unique_ptr<robolab::Body> body;
    std::mutex mutex;

    ArticulatedRunner(const std::string &task, py::object model, py::object data, Array obs,
                      const std::string &policy, double effort, py::dict weights, py::dict gait,
                      double impulse_y, int impulse_step, py::tuple references) {
        auto mj = py::module_::import("mujoco");
        if (!py::isinstance(model, mj.attr("MjModel")) || !py::isinstance(data, mj.attr("MjData")))
            throw std::invalid_argument("Expected a MuJoCo model and data");
        if (!model.is(data.attr("model")))
            throw std::invalid_argument("Data belongs to a different MuJoCo model");
        const auto sig = mj.attr("mjtState").attr("mjSTATE_INTEGRATION");
        py::array_t<unsigned char> bytes(mj.attr("mj_sizeModel")(model).cast<int>());
        mj.attr("mj_saveModel")(model, py::none(), bytes);
        Array state(mj.attr("mj_stateSize")(model, sig).cast<int>());
        mj.attr("mj_getState")(model, data, state, sig);
        robolab::Tensors tensors;
        for (auto item : weights) {
            auto values = py::cast<Array>(item.second);
            tensors.emplace(item.first.cast<std::string>(),
                            std::vector<double>(values.data(), values.data() + values.size()));
        }
        robolab::Gait parameters;
        if (policy == "gait" || policy == "heading" || policy == "stride" || policy == "sprint") {
            parameters = {gait["frequency_hz"].cast<double>(),
                          gait["bias"].cast<std::vector<double>>(),
                          gait["amplitude"].cast<std::vector<double>>(),
                          gait["phase"].cast<std::vector<double>>()};
            if (policy == "sprint" || (policy == "stride" && gait.contains("feedback"))) {
                auto feedback = gait["feedback"].cast<py::dict>();
                parameters.steering = feedback["steering"].cast<double>();
                parameters.yaw_rate = feedback["yaw_rate"].cast<double>();
                parameters.velocity = feedback["velocity"].cast<double>();
                parameters.displacement = feedback["displacement"].cast<double>();
            }
        }
        std::array<std::vector<unsigned char>, 2> models;
        if (references.size() != (policy == "tqc-load" ? 2u : 0u))
            throw std::invalid_argument("Unexpected number of reference models");
        for (std::size_t i = 0; i < references.size(); ++i) {
            py::object ref = references[i];
            if (!py::isinstance(ref, mj.attr("MjModel")) || ref.is(model))
                throw std::invalid_argument("Expected a separate reference model");
            py::array_t<unsigned char> buffer(mj.attr("mj_sizeModel")(ref).cast<int>());
            mj.attr("mj_saveModel")(ref, py::none(), buffer);
            models[i].assign(buffer.data(), buffer.data() + buffer.size());
        }
        body = std::make_unique<robolab::Body>(
            task, std::span(bytes.data(), bytes.size()), std::span(state.data(), state.size()),
            std::span(obs.data(), obs.size()), policy, effort, std::move(tensors),
            std::move(parameters), impulse_y, impulse_step, models[0], models[1]);
    }

    py::dict step() {
        std::unique_lock lock(mutex, std::try_to_lock);
        if (!lock.owns_lock())
            throw std::runtime_error("Concurrent simulation step");
        robolab::Snapshot f;
        {
            py::gil_scoped_release release;
            f = body->step();
        }
        auto frame = py::dict(
            "control_rms"_a = f.control_rms, "applied_y"_a = f.applied_y, "tick"_a = f.tick,
            "steps"_a = f.steps, "t"_a = f.t, "dt"_a = f.dt, "done"_a = f.done, "body"_a = f.torso,
            "reward"_a = f.reward, "segments"_a = f.segments, "radii"_a = f.radii,
            "contacts"_a = f.contacts, "episode_return"_a = f.total, "forward_m"_a = f.forward,
            "lateral_m"_a = f.lateral, "inference_ms"_a = f.inference_ms);
        if (f.load_gain) {
            frame["estimated_payload"] = py::cast(f.estimated_payload);
            frame["load_gain"] = *f.load_gain;
        }
        return frame;
    }
};
} // namespace

PYBIND11_MODULE(robolab_bodies, m) {
    py::class_<ArticulatedRunner>(m, "Body", py::module_local())
        .def(py::init<const std::string &, py::object, py::object, Array, const std::string &,
                      double, py::dict, py::dict, double, int, py::tuple>(),
             "task"_a, "model"_a, "data"_a, "obs"_a, "policy"_a, "effort"_a, "weights"_a, "gait"_a,
             "impulse_y"_a = 0., "impulse_step"_a = 40, "references"_a = py::tuple())
        .def("step", &ArticulatedRunner::step);
}
