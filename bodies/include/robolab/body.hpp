#pragma once

#include <control_lab/actor.hpp>
#include <robotics_sim/body_metrics.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace robolab {
using Point = std::array<double, 3>;
using Tensors = std::map<std::string, std::vector<double>>;
using Clock = std::chrono::steady_clock;

struct Gait {
    double frequency{};
    std::vector<double> bias, amplitude, phase;

    void validate(std::size_t nu) const {
        if (!(frequency > 0 && frequency < 10) || bias.size() != nu || amplitude.size() != nu ||
            phase.size() != nu)
            throw std::invalid_argument("Invalid gait dimensions or frequency");
        for (std::size_t i = 0; i < nu; ++i)
            if (!std::isfinite(phase[i]) ||
                !(amplitude[i] >= 0 && std::abs(bias[i]) + amplitude[i] <= 1))
                throw std::invalid_argument("Invalid gait parameters");
    }
};

struct Snapshot {
    int tick, steps, contacts;
    double t, dt, reward = 0, total, forward, lateral, inference_ms = 0;
    Point torso;
    std::vector<std::array<Point, 2>> segments;
    std::vector<double> radii;
    std::optional<std::string> done;
};

// Each simulation owns its MuJoCo model and state. Python supplies a seeded
// reset once and consumes snapshots, with no callbacks inside the physics loop.
class Body {
    using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
    using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
    Model model_;
    robotics_sim::BodyMetrics metrics_;
    Data data_;
    std::string policy_;
    double effort_, start_, start_y_, total_ = 0;
    int steps_ = 0, tick_ = 0, stride_, limit_;
    bool done_ = false;
    std::optional<control_lab::Actor> actor_;
    std::vector<double> observation_;
    Gait gait_;

    static mjModel *load(std::span<const unsigned char> bytes) {
        if (mj_version() != mjVERSION_HEADER)
            throw std::runtime_error("Incompatible MuJoCo ABI");
        auto *model = mj_loadModelBuffer(bytes.data(), bytes.size());
        if (!model)
            throw std::invalid_argument("Failed to load reset model");
        return model;
    }

    // Experimental virtual heading in the Humanoid-v5 observation basis.
    // Never alter simulator state or reference scoring. t is the 1-based
    // policy call index, independent of the Studio rendering stride.
    static void rotate_observation(std::span<double> obs, int t) {
        if (obs.size() != 348)
            throw std::invalid_argument("Expected Humanoid-v5 observation");
        const double yaw = -0.198 * std::min(1., t / 200.);
        const double c = std::cos(yaw), s = std::sin(yaw);
        const double a = std::cos(yaw / 2), b = std::sin(yaw / 2);
        const auto rotate = [&](int i) {
            const double x = obs[i], y = obs[i + 1];
            obs[i] = c * x - s * y;
            obs[i + 1] = s * x + c * y;
        };
        // Left-multiply root quaternion by the world Z rotation.
        const double w = obs[1], x = obs[2], y = obs[3], z = obs[4];
        obs[1] = a * w - b * z;
        obs[2] = a * x - b * y;
        obs[3] = a * y + b * x;
        obs[4] = a * z + b * w;
        rotate(22);  // root linear velocity
        for (int i = 45; i < 175; i += 10) {
            const double xx = obs[i], yy = obs[i + 1], xy = obs[i + 3];
            obs[i] = c * c * xx + s * s * yy - 2 * c * s * xy;
            obs[i + 1] = s * s * xx + c * c * yy + 2 * c * s * xy;
            obs[i + 3] = c * s * (xx - yy) + (c * c - s * s) * xy;
            rotate(i + 4); // XZ and YZ
            rotate(i + 6); // first moments
        }
        for (int i = 175; i < 253; i += 3) rotate(i); // body velocities
        for (int i = 270; i < 348; i += 3) rotate(i); // external forces and moments
    }

    void control(Snapshot &f) {
        auto *d = data_.get();
        const auto *m = model_.get();
        if (actor_) {
            const auto begin = Clock::now();
            // Each observation is consumed once and replaced after mj_step.
            if (policy_ == "tqc-ramp")
                rotate_observation(observation_, steps_ + 1);
            auto action = actor_->action(observation_);
            std::copy(action.begin(), action.end(), d->ctrl);
            f.inference_ms +=
                std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
            return;
        }
        double correction = 0;
        if (policy_ == "heading") {
            // Ant-v5 excludes world X and Y. Read only orientation and body z rate.
            const auto &o = observation_;
            const double w = o[1], x = o[2], y = o[3], z = o[4];
            const double yaw = std::atan2(2 * (w * z + x * y), w * w + x * x - y * y - z * z);
            correction = effort_ * std::clamp(0.8 * yaw + 0.03 * o[18], -0.1, 0.1);
        }
        const double angle = 2 * std::numbers::pi * gait_.frequency * d->time;
        for (int i = 0; i < m->nu; ++i) {
            double signal = 0;
            if (policy_ == "wave")
                signal = std::sin(2 * std::numbers::pi * d->time + i * 0.8);
            if (policy_ == "pulse")
                signal = i == 0 && d->time < 0.15;
            if (policy_ == "gait" || policy_ == "heading")
                signal = gait_.bias[i] + gait_.amplitude[i] * std::sin(angle + gait_.phase[i]);
            d->ctrl[i] = signal * effort_ * m->actuator_ctrlrange[2 * i + 1];
            if (policy_ == "heading" && i % 2 == 0)
                d->ctrl[i] += correction;
        }
    }

    void geometry(Snapshot &f) {
        const auto *m = model_.get();
        auto *d = data_.get();
        mj_forward(m, d);
        f.contacts = d->ncon;
        std::copy_n(d->xpos + 3, 3, f.torso.begin());
        for (int i = 0; i < m->ngeom; ++i) {
            if (m->geom_type[i] != mjGEOM_CAPSULE && m->geom_type[i] != mjGEOM_SPHERE)
                continue;
            std::array<Point, 2> ends{};
            for (int j = 0; j < 3; ++j) {
                const double center = d->geom_xpos[3 * i + j];
                const double axis = d->geom_xmat[9 * i + 3 * j + 2] * m->geom_size[3 * i + 1];
                ends[0][j] = std::nearbyint((center - axis) * 1e5) / 1e5;
                ends[1][j] = std::nearbyint((center + axis) * 1e5) / 1e5;
            }
            f.segments.push_back(ends);
            f.radii.push_back(m->geom_size[3 * i]);
        }
    }

  public:
    Body(const std::string &task, std::span<const unsigned char> bytes,
         std::span<const double> state, std::span<const double> observation,
         const std::string &policy, double effort, Tensors tensors, Gait gait)
        : model_(load(bytes), mj_deleteModel), metrics_(task, model_.get()),
          data_(mj_makeData(model_.get()), mj_deleteData), policy_(policy), effort_(effort),
          observation_(observation.begin(), observation.end()), gait_(std::move(gait)) {
        if (!data_)
            throw std::runtime_error("Cannot allocate MuJoCo data");
        if (!(effort >= 0 && effort <= 1))
            throw std::invalid_argument("Invalid effort");
        if (state.size() !=
                static_cast<std::size_t>(mj_stateSize(model_.get(), mjSTATE_INTEGRATION)) ||
            !std::all_of(state.begin(), state.end(), [](double x) { return std::isfinite(x); }))
            throw std::invalid_argument("Invalid initial state");
        mj_setState(model_.get(), data_.get(), state.data(), mjSTATE_INTEGRATION);
        start_ = data_->qpos[0];
        start_y_ = data_->qpos[1];
        if (policy == "tqc" || policy == "tqc-ramp" || policy == "ppo") {
            if (task != "humanoid")
                throw std::invalid_argument("Expected Humanoid actor");
            actor_.emplace(policy == "tqc-ramp" ? "tqc" : policy, std::move(tensors));
        } else if (policy == "gait" || policy == "heading") {
            if (policy == "heading" && (task != "ant" || observation_.size() != 105 ||
                                        !std::all_of(observation_.begin(), observation_.end(),
                                                     [](double x) { return std::isfinite(x); })))
                throw std::invalid_argument("Expected a finite Ant-v5 observation");
            if (task == "humanoid")
                throw std::invalid_argument("No periodic Humanoid gait");
            gait_.validate(model_->nu);
        } else if (policy != "wave" && policy != "pulse" && policy != "passive") {
            throw std::invalid_argument("Unknown simulation policy");
        }
        stride_ = std::max(1, static_cast<int>(std::lround(1 / (30 * metrics_.dt()))));
        limit_ = actor_ ? 500 : 450;
    }

    Snapshot step() {
        if (done_)
            throw std::runtime_error("Reset the finished simulation");
        Snapshot f{};
        auto *d = data_.get();
        auto *m = model_.get();
        if (tick_ > 0) {
            for (int i = 0; i < stride_; ++i) {
                control(f);
                const double before = metrics_.progress(d);
                for (int j = 0; j < metrics_.frame_skip(); ++j)
                    mj_step(m, d);
                mj_rnePostConstraint(m, d);
                auto result = metrics_.evaluate(d, before);
                observation_ = std::move(result.observation);
                f.reward += result.reward;
                ++steps_;
                if (result.terminated || steps_ >= 1000) {
                    f.done = result.terminated ? "terminated" : "timeout";
                    break;
                }
            }
        }
        geometry(f);
        total_ += f.reward;
        if (!f.done && tick_ >= limit_)
            f.done = "timeout";
        done_ = f.done.has_value();
        f.tick = tick_++;
        f.steps = steps_;
        f.t = d->time;
        f.dt = stride_ * metrics_.dt();
        f.total = total_;
        f.forward = d->qpos[0] - start_;
        f.lateral = d->qpos[1] - start_y_;
        return f;
    }
};
} // namespace robolab
