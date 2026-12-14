#pragma once

#include <control_lab/actor.hpp>
#include <robolab/payload.hpp>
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

    // The original stride gains remain valid for older callers without a feedback block.
    double steering = 1.2046776118351596, yaw_rate = 0.03 * 0.36844908865500414;
    double velocity = 0.25, displacement = 0.2;

    void validate(std::size_t nu) const {
        for (const auto gain : {steering, yaw_rate, velocity, displacement})
            if (!(gain >= 0 && gain <= 2))
                throw std::invalid_argument("Invalid Ant feedback gain");
        if (!(frequency > 0 && frequency < 10) || bias.size() != nu || amplitude.size() != nu ||
            phase.size() != nu)
            throw std::invalid_argument("Invalid gait dimensions or frequency");
        for (std::size_t i = 0; i < nu; ++i)
            if (!std::isfinite(phase[i]) ||
                !(amplitude[i] >= 0 && std::abs(bias[i]) + amplitude[i] <= 1))
                throw std::invalid_argument("Invalid gait parameters");
    }
};

// Experimental Ant selector. Only the first 64 completed steps contribute.
// The statistic measures observed contact forces, not the floor coefficient.
struct Traction {
    Gait blend;
    std::string mode = "sampling";
    std::optional<double> ratio;

    void update(Gait &gait, std::span<const double> obs, int steps, double dt) {
        constexpr int window = 64;
        if (steps < 1 || steps > window)
            return;
        // Ant-v5 has 27 position/velocity channels and 13 six-axis wrenches.
        // Skip nearly zero and clipped normal forces.
        for (int i = 30; i < 105; i += 6) {
            const double x = obs[i], y = obs[i + 1], z = obs[i + 2];
            if (z > 0.02 && z < 0.999)
                ratio = std::max(ratio.value_or(0.), std::sqrt(x * x + y * y) / z);
        }
        if (steps != window)
            return;
        if (!ratio || *ratio >= 0.58) {
            mode = "sprint";
            return;
        }
        const double previous = gait.frequency;
        if (*ratio < 0.365) {
            mode = "low";
            gait.frequency = 1.25;
        } else {
            mode = "blend";
            gait = std::move(blend);
        }
        // Preserve oscillator phase and the Sprint steering history.
        const double shift = 2 * std::numbers::pi * (previous - gait.frequency) * (steps * dt);
        for (auto &phase : gait.phase)
            phase += shift;
    }
};

struct Snapshot {
    int tick, steps, contacts;
    double t, dt, reward = 0, total, forward, lateral, inference_ms = 0;
    double control_rms = 0, applied_y = 0;
    std::optional<double> estimated_payload, load_gain, contact_ratio;
    std::optional<double> identified_payload, identified_offset_m;
    std::string traction_mode;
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
    std::optional<PayloadEstimator> estimator_;
    std::vector<double> observation_;
    Gait gait_;
    std::optional<Traction> traction_;
    double filtered_vy_ = 0, estimated_y_ = 0;
    bool mirrored_ = false;
    double mirror_yaw_ = 0;
    double impulse_y_ = 0, squared_ = 0;
    int impulse_step_ = 40;
    int torso_ = -1;

    static mjModel *load(std::span<const unsigned char> bytes) {
        if (mj_version() != mjVERSION_HEADER)
            throw std::runtime_error("Incompatible MuJoCo ABI");
        auto *model = mj_loadModelBuffer(bytes.data(), bytes.size());
        if (!model)
            throw std::invalid_argument("Failed to load reset model");
        return model;
    }

    // Stock Humanoid-v5 with co-located torso ballast. Restore the reference
    // center of mass for observed inertias and velocities before TQC scaling.
    // Estimate added mass from the observation only. Return a motor gain.
    static float compensate_ballast(std::span<double> obs) {
        constexpr double torso = 8.907462370478262, total = 42.11603049212989;
        if (obs.size() != 348)
            throw std::invalid_argument("Expected Humanoid-v5 observation");
        const double added = obs[54] - torso;
        if (!(added >= -1e-9 && added <= total * 0.25 + 1e-9))
            throw std::invalid_argument("Unexpected Humanoid torso mass");
        if (added <= 1e-9)
            return 1.f;
        const double scale = torso / obs[54];
        // New relative position = observed position + (loaded COM - reference COM).
        const double shift = added / total / obs[54];
        const double x = shift * obs[51], y = shift * obs[52], z = shift * obs[53];
        for (int i = 45; i < 175; i += 10) {
            const double sx = obs[i + 6], sy = obs[i + 7], sz = obs[i + 8], m = obs[i + 9];
            obs[i] += 2 * (y * sy + z * sz) + m * (y * y + z * z);
            obs[i + 1] += 2 * (x * sx + z * sz) + m * (x * x + z * z);
            obs[i + 2] += 2 * (x * sx + y * sy) + m * (x * x + y * y);
            obs[i + 3] -= x * sy + y * sx + m * x * y;
            obs[i + 4] -= x * sz + z * sx + m * x * z;
            obs[i + 5] -= y * sz + z * sy + m * y * z;
            obs[i + 6] += m * x;
            obs[i + 7] += m * y;
            obs[i + 8] += m * z;
        }
        for (int i = 45; i < 55; ++i)
            obs[i] *= scale;
        for (int i = 175; i < 253; i += 6) {
            obs[i + 3] -= obs[i + 1] * z - obs[i + 2] * y;
            obs[i + 4] -= obs[i + 2] * x - obs[i] * z;
            obs[i + 5] -= obs[i] * y - obs[i + 1] * x;
        }
        return static_cast<float>(1. + added / total);
    }

    // Humanoid-v5 has opposite left/right hip axes and shoulder angle conventions.
    // The first two abdominal joints are reversed in actuator order.
    static void mirror_joints(std::span<double> joints, bool actuators) {
        if (joints.size() != 17)
            throw std::invalid_argument("Expected 17 Humanoid-v5 joints");
        std::swap_ranges(joints.begin() + 3, joints.begin() + 7, joints.begin() + 7);
        std::swap_ranges(joints.begin() + 11, joints.begin() + 14, joints.begin() + 14);
        for (int i : {actuators ? 1 : 0, 2, 11, 12, 14, 15})
            joints[i] = -joints[i];
    }

    // Reflect across the XZ plane. Polar vectors flip Y and axial vectors flip X,Z.
    void update_mirror(std::span<double> obs) {
        if (obs.size() != 348)
            throw std::invalid_argument("Expected Humanoid-v5 observation");
        if (!mirrored_) {
            if (obs[23] >= -0.85)
                return;
            mirrored_ = true;
            mirror_yaw_ = -0.10;
        }
        for (int i : {2, 4, 23, 25, 27})
            obs[i] = -obs[i];
        for (int i : {5, 28, 253})
            mirror_joints(obs.subspan(i, 17), false);
        for (int start : {45, 175, 270}) {
            const int width = start == 45 ? 10 : 6;
            auto first = obs.begin() + start;
            std::swap_ranges(first + 3 * width, first + 6 * width, first + 6 * width);
            std::swap_ranges(first + 9 * width, first + 11 * width, first + 11 * width);
            for (int i = 0; i < 13; ++i) {
                auto block = first + i * width;
                if (width == 10) {
                    for (int j : {3, 5, 7}) // XY, YZ, first moment Y
                        block[j] = -block[j];
                } else {
                    for (int j : {0, 2, 4}) // angular/linear velocity or torque/force
                        block[j] = -block[j];
                }
            }
        }
    }

    // Experimental virtual heading in the Humanoid-v5 observation basis.
    // Never alter simulator state or reference scoring. t is the 1-based
    // policy call index, independent of the Studio rendering stride.
    static void rotate_observation(std::span<double> obs, int t, bool soft, double offset) {
        if (obs.size() != 348)
            throw std::invalid_argument("Expected Humanoid-v5 observation");
        const double p = std::min(1., t / 100.);
        const double yaw =
            soft ? -0.22 * ((3. - 2. * p) * p * p) + offset : -0.198 * std::min(1., t / 200.);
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
        rotate(22); // root linear velocity
        for (int i = 45; i < 175; i += 10) {
            const double xx = obs[i], yy = obs[i + 1], xy = obs[i + 3];
            obs[i] = c * c * xx + s * s * yy - 2 * c * s * xy;
            obs[i + 1] = s * s * xx + c * c * yy + 2 * c * s * xy;
            obs[i + 3] = c * s * (xx - yy) + (c * c - s * s) * xy;
            rotate(i + 4); // XZ and YZ
            rotate(i + 6); // first moments
        }
        for (int i = 175; i < 253; i += 3)
            rotate(i); // body velocities
        for (int i = 270; i < 348; i += 3)
            rotate(i); // external forces and moments
    }

    void control(Snapshot &f) {
        auto *d = data_.get();
        const auto *m = model_.get();
        if (actor_) {
            const auto begin = Clock::now();
            // Each observation is consumed once and replaced after mj_step.
            const bool track = policy_ == "tqc-track";
            const bool mirror = policy_ == "tqc-mirror" || track;
            const bool soft = policy_ == "tqc-soft" || mirror;
            const bool ballast = policy_ == "tqc-ballast";
            float gain = ballast ? compensate_ballast(observation_) : 1.f;
            if (estimator_) {
                observation_ =
                    estimator_->reconstruct(std::span<const double>(observation_).first(45),
                                            std::span<const double>(d->ctrl, 17));
                gain = estimator_->gain();
            }
            // Integrate in the original observation basis, before any reflection.
            // The reset observation precedes motion and contributes no displacement.
            if (track && steps_ > 0) {
                const double vy = observation_[23];
                estimated_y_ += metrics_.dt() * vy;
                filtered_vy_ += 0.03 * (vy - filtered_vy_);
            }
            if (mirror)
                update_mirror(observation_);
            double offset = mirror_yaw_;
            if (track && steps_ >= 220) {
                const double blend = std::min(1., (steps_ + 1 - 220) / 120.);
                const double correction = 0.18 * estimated_y_ + 0.12 * filtered_vy_;
                offset += (mirrored_ ? -blend : blend) * std::clamp(correction, -0.10, 0.10);
            }
            if (policy_ == "tqc-ramp" || soft || ballast || estimator_)
                rotate_observation(observation_, steps_ + 1, soft, offset);
            auto action = actor_->action(observation_);
            if (mirrored_) {
                mirror_joints(action, true);
                mirror_yaw_ *= 0.97;
            }
            if (gain > 1.f)
                for (double &u : action)
                    u = std::clamp(static_cast<float>(u) * gain, -0.4f, 0.4f);
            if (soft && steps_ < 10)
                for (auto &u : action)
                    u *= 0.8;
            std::copy(action.begin(), action.end(), d->ctrl);
            f.inference_ms +=
                std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
            return;
        }
        const bool stride = policy_ == "stride" || policy_ == "sprint" || traction_;
        double correction = 0;
        if (policy_ == "heading" || stride) {
            // Ant-v5 excludes world X and Y. Read only orientation and body z rate.
            const auto &o = observation_;
            const double w = o[1], x = o[2], y = o[3], z = o[4];
            const double yaw = std::atan2(2 * (w * z + x * y), w * w + x * x - y * y - z * z);
            if (stride) {
                if (traction_)
                    traction_->update(gait_, o, steps_, metrics_.dt());
                // Integrate observed Y velocity. The controller never sees evaluator coordinates.
                filtered_vy_ += 0.2 * (o[14] - filtered_vy_);
                estimated_y_ += metrics_.dt() * o[14];
                const double error = 0.8 * yaw + gait_.yaw_rate * o[18] +
                                     gait_.velocity * filtered_vy_ +
                                     gait_.displacement * estimated_y_;
                correction = effort_ * gait_.steering * std::clamp(error, -0.1, 0.1);
            } else {
                correction = effort_ * std::clamp(0.8 * yaw + 0.03 * o[18], -0.1, 0.1);
            }
        }
        const double angle = 2 * std::numbers::pi * gait_.frequency * d->time;
        for (int i = 0; i < m->nu; ++i) {
            double signal = 0;
            if (policy_ == "wave")
                signal = std::sin(2 * std::numbers::pi * d->time + i * 0.8);
            if (policy_ == "pulse")
                signal = i == 0 && d->time < 0.15;
            if (policy_ == "gait" || policy_ == "heading" || stride)
                signal = gait_.bias[i] + gait_.amplitude[i] * std::sin(angle + gait_.phase[i]);
            d->ctrl[i] = signal * effort_ * m->actuator_ctrlrange[2 * i + 1];
            if ((policy_ == "heading" || stride) && i % 2 == 0)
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
         const std::string &policy, double effort, Tensors tensors, Gait gait, double impulse_y = 0,
         int impulse_step = 40, std::span<const unsigned char> stock = {},
         std::span<const unsigned char> loaded = {}, std::optional<Gait> blend = {})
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
        if (impulse_step < 1 || impulse_step > 1000 || !std::isfinite(impulse_y) ||
            std::abs(impulse_y) > 30 || (impulse_y != 0 && task != "humanoid"))
            throw std::invalid_argument("Unsupported lateral impulse");
        if (impulse_y != 0) {
            torso_ = mj_name2id(model_.get(), mjOBJ_BODY, "torso");
            if (torso_ < 1)
                throw std::invalid_argument("Expected a torso");
            impulse_y_ = impulse_y;
            impulse_step_ = impulse_step;
        }
        start_ = data_->qpos[0];
        start_y_ = data_->qpos[1];
        if (policy == "tqc" || policy == "tqc-ramp" || policy == "tqc-soft" ||
            policy == "tqc-ballast" || policy == "tqc-mirror" || policy == "tqc-track" ||
            policy == "tqc-load" || policy == "tqc-identify" || policy == "ppo") {
            if (task != "humanoid")
                throw std::invalid_argument("Expected Humanoid actor");
            if (policy == "tqc-load" || policy == "tqc-identify") {
                if (stock.empty() || loaded.empty() || observation_.size() != 348)
                    throw std::invalid_argument("Expected independent Humanoid reference models");
                estimator_.emplace(Model(load(stock), mj_deleteModel),
                                   Model(load(loaded), mj_deleteModel), policy == "tqc-identify");
            }
            actor_.emplace(policy == "ppo" ? "ppo" : "tqc", std::move(tensors));
        } else if (policy == "gait" || policy == "heading" || policy == "stride" ||
                   policy == "sprint" || policy == "traction") {
            if (policy != "gait" &&
                (task != "ant" || observation_.size() != 105 ||
                 !std::all_of(observation_.begin(), observation_.end(),
                              [](double x) { return std::isfinite(x); })))
                throw std::invalid_argument("Expected a finite Ant-v5 observation");
            if (task == "humanoid")
                throw std::invalid_argument("No periodic Humanoid gait");
            gait_.validate(model_->nu);
            if (policy == "traction") {
                if (!blend)
                    throw std::invalid_argument("Expected a blended Ant gait");
                blend->validate(model_->nu);
                traction_.emplace(std::move(*blend));
            }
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
                for (int j = 0; j < m->nu; ++j)
                    squared_ += d->ctrl[j] * d->ctrl[j];
                // Deliver an external impulse for one environment step (all physics substeps).
                // The controller only observes its consequences on the following step.
                const bool push = steps_ + 1 == impulse_step_ && impulse_y_ != 0;
                if (push) {
                    d->xfrc_applied[6 * torso_ + 1] = impulse_y_ / metrics_.dt();
                    f.applied_y = impulse_y_;
                }
                const double before = metrics_.progress(d);
                for (int j = 0; j < metrics_.frame_skip(); ++j)
                    mj_step(m, d);
                mj_rnePostConstraint(m, d);
                auto result = metrics_.evaluate(d, before);
                if (push)
                    d->xfrc_applied[6 * torso_ + 1] = 0;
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
        if (traction_) {
            f.traction_mode = traction_->mode;
            f.contact_ratio = traction_->ratio;
        }
        if (estimator_) {
            f.estimated_payload = estimator_->estimate();
            f.load_gain = estimator_->gain();
            f.identified_payload = estimator_->identified_payload();
            f.identified_offset_m = estimator_->identified_offset_m();
        }
        if (steps_)
            f.control_rms = std::sqrt(squared_ / (steps_ * m->nu));
        f.forward = d->qpos[0] - start_;
        f.lateral = d->qpos[1] - start_y_;
        return f;
    }
};
} // namespace robolab
