#pragma once

#include <robotics_sim/body_metrics.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace robolab {

// One episode. Both models are independent references. The only live
// inputs are 22 generalized positions, 23 velocities and the last action.
class PayloadEstimator {
    using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
    using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
    using Values = std::span<const double>;
    Model stock_, heavy_;
    robotics_sim::BodyMetrics metrics_;
    Data data_;
    std::array<double, 45> initial_{};
    unsigned tick_ = 0;
    std::optional<double> estimate_;
    bool identify_;
    std::optional<double> identified_payload_, identified_offset_m_;
    float gain_ = 1.f;
    double adjustment_ = 0.;

    static Data allocate(const mjModel *model) {
        Data data(mj_makeData(model), mj_deleteData);
        if (!data)
            throw std::runtime_error("Cannot allocate Humanoid reference data");
        return data;
    }

    static void populate(mjData *data, Values state, Values previous) {
        // Gymnasium excludes the two global horizontal coordinates.
        std::copy_n(state.begin(), 22, data->qpos + 2);
        std::copy_n(state.begin() + 22, 23, data->qvel);
        std::copy(previous.begin(), previous.end(), data->ctrl);
    }

    std::array<double, 23> predict(const mjModel *model, Values previous) const {
        auto data = allocate(model);
        populate(data.get(), initial_, previous);
        mj_forward(model, data.get());
        for (int i = 0; i < metrics_.frame_skip(); ++i)
            mj_step(model, data.get());
        std::array<double, 23> result;
        std::copy_n(data->qvel, result.size(), result.begin());
        return result;
    }

    // Resolve a translated torso-like payload in the stock XZ principal plane.
    // Each evaluation starts from the same immutable mass properties.
    static void configure(mjModel *m, const mjModel *stock, int i, double p, double x) {
        const double m0 = stock->body_mass[i], added = p * mj_getTotalmass(stock);
        m->body_mass[i] = m0 + added;
        m->body_ipos[3 * i] = stock->body_ipos[3 * i] + added / (m0 + added) * x;
        const auto *q = stock->body_iquat + 4 * i;
        const auto *inertia = stock->body_inertia + 3 * i;
        auto *out = m->body_inertia + 3 * i;
        auto *axes = m->body_iquat + 4 * i;
        const double scale = 1. + added / m0;
        const double a = inertia[0] * scale, b = inertia[1] * scale, c = inertia[2] * scale;
        if (x == 0. || added == 0.) {
            std::copy_n(q, 4, axes);
            out[0] = a;
            out[1] = b;
            out[2] = c;
            return;
        }
        const double cos0 = 1. - 2. * q[2] * q[2], sin0 = 2. * q[0] * q[2];
        const double parallel = m0 * added / (m0 + added) * x * x;
        const double xx = a * cos0 * cos0 + c * sin0 * sin0;
        const double zz = a * sin0 * sin0 + c * cos0 * cos0 + parallel;
        const double xz = (c - a) * sin0 * cos0;
        const double spread = std::hypot(xx - zz, 2. * xz);
        const double half = 0.25 * std::atan2(-2. * xz, xx - zz);
        out[0] = (xx + zz + spread) / 2.;
        out[1] = b + parallel;
        out[2] = (xx + zz - spread) / 2.;
        axes[0] = std::cos(half);
        axes[1] = axes[3] = 0.;
        axes[2] = std::sin(half);
    }

    void identify(Values state, Values previous, double estimate) {
        const int i = mj_name2id(stock_.get(), mjOBJ_BODY, "torso");
        if (i < 1 || stock_->body_mass[i] <= 0. || stock_->body_iquat[4 * i + 1] != 0. ||
            stock_->body_iquat[4 * i + 3] != 0. ||
            stock_->body_inertia[3 * i] <= stock_->body_inertia[3 * i + 2])
            throw std::invalid_argument("Expected stock Humanoid-v5 torso axes");

        // Never mutate the reconstruction model or read the trial's geometry.
        Model model(mj_copyModel(nullptr, stock_.get()), mj_deleteModel);
        if (!model)
            throw std::runtime_error("Cannot duplicate Humanoid reference model");
        auto data = allocate(model.get());
        auto response = [&](double p, double x) {
            configure(model.get(), stock_.get(), i, p, x);
            mj_setConst(model.get(), data.get());
            mj_resetData(model.get(), data.get());
            populate(data.get(), initial_, previous);
            mj_forward(model.get(), data.get());
            for (int j = 0; j < metrics_.frame_skip(); ++j)
                mj_step(model.get(), data.get());
            std::array<double, 23> result;
            std::copy_n(data->qvel, result.size(), result.begin());
            return result;
        };

        // Three bounded Gauss-Newton steps on the first velocity response.
        // At negligible mass the offset is unobservable. Singular fits stay absent.
        double p = std::clamp(estimate, 0., 0.25), x = 0.;
        for (int step = 0; step < 3 && p >= 0.001; ++step) {
            const auto base = response(p, x);
            const double hp = p < 0.2495 ? 0.0005 : -0.0005;
            const double hx = x < 0.0795 ? 0.0005 : -0.0005;
            const auto dpred = response(p + hp, x);
            const auto dxpred = response(p, x + hx);
            double aa = 0., ab = 0., bb = 0., ar = 0., br = 0.;
            for (std::size_t j = 0; j < base.size(); ++j) {
                const double a = (dpred[j] - base[j]) / hp, b = (dxpred[j] - base[j]) / hx;
                const double r = state[22 + j] - base[j];
                aa += a * a;
                ab += a * b;
                bb += b * b;
                ar += a * r;
                br += b * r;
            }
            const double det = aa * bb - ab * ab;
            if (!std::isfinite(det) || det <= 1e-9 * aa * bb || std::min(aa, bb) < 1e-10)
                return;
            const double dp = (ar * bb - br * ab) / det;
            const double dx = (br * aa - ar * ab) / det;
            if (!std::isfinite(dp) || !std::isfinite(dx))
                return;
            p = std::clamp(p + std::clamp(dp, -0.04, 0.04), 0., 0.25);
            x = std::clamp(x + std::clamp(dx, -0.04, 0.04), -0.08, 0.08);
        }
        identified_payload_ = p;
        if (p >= 0.001)
            identified_offset_m_ = x;
    }

    void calibrate(Values state, Values previous) {
        // Project the observed response to the first action onto the
        // difference between unloaded and ten-percent-load predictions.
        const auto base = predict(stock_.get(), previous);
        const auto loaded = predict(heavy_.get(), previous);
        double signal = 0., projection = 0.;
        for (std::size_t i = 0; i < base.size(); ++i) {
            const double delta = loaded[i] - base[i];
            signal += delta * delta;
            projection += (state[22 + i] - base[i]) * delta;
        }
        if (!std::isfinite(signal) || signal <= 1e-10)
            throw std::invalid_argument("Insufficient excitation to estimate added mass");
        const double fraction = 0.1 * projection / signal;
        if (!std::isfinite(fraction))
            throw std::invalid_argument("Invalid load estimate");
        estimate_ = fraction;
        gain_ = static_cast<float>(1. + std::clamp(2. * fraction, 0., 0.35));
        const double applied = (static_cast<double>(gain_) - 1.) / 2.;
        adjustment_ = 0.30 * std::clamp((applied - 0.125) / 0.015, 0., 1.);
        // The optional diagnostic must not change the control estimate or gain.
        if (identify_)
            identify(state, previous, fraction);
    }

  public:
    PayloadEstimator(Model stock, Model heavy, bool identify = false)
        : stock_(std::move(stock)), heavy_(std::move(heavy)), metrics_("humanoid", stock_.get()),
          data_(allocate(stock_.get())), identify_(identify) {
        const robotics_sim::BodyMetrics loaded("humanoid", heavy_.get());
        if (loaded.frame_skip() != metrics_.frame_skip() ||
            std::abs(mj_getTotalmass(heavy_.get()) / mj_getTotalmass(stock_.get()) - 1.1) > 1e-9)
            throw std::invalid_argument("Expected stock and ten-percent-load reference models");
    }

    float gain() const { return gain_; }
    std::optional<double> estimate() const { return estimate_; }

    std::optional<double> identified_payload() const { return identified_payload_; }
    std::optional<double> identified_offset_m() const { return identified_offset_m_; }

    std::vector<double> reconstruct(Values state, Values previous) {
        const auto finite = [](double v) { return std::isfinite(v); };
        if (state.size() != 45 || previous.size() != 17 ||
            !std::all_of(state.begin(), state.end(), finite) ||
            !std::all_of(previous.begin(), previous.end(), finite))
            throw std::invalid_argument("Expected 45 finite Humanoid state and 17 action values");
        // Gym's reset noise perturbs the root quaternion before integration.
        double norm2 = 0.;
        for (int i = 1; i <= 4; ++i)
            norm2 += state[i] * state[i];
        if (!(norm2 >= 0.75 * 0.75 && norm2 <= 1.25 * 1.25))
            throw std::invalid_argument("Invalid Humanoid root quaternion");
        if (tick_ == 0)
            std::copy(state.begin(), state.end(), initial_.begin());
        else if (tick_ == 1)
            calibrate(state, previous);

        auto *data = data_.get();
        populate(data, state, previous);
        std::fill_n(data->qacc_warmstart, 23, 0.);
        mj_forward(stock_.get(), data);
        mj_rnePostConstraint(stock_.get(), data);
        auto obs = metrics_.observe(data);
        std::copy(state.begin(), state.end(), obs.begin());
        // Change only the policy reference after reconstructing contact forces.
        obs[24] -= adjustment_;
        ++tick_;
        return obs;
    }
};

} // namespace robolab
