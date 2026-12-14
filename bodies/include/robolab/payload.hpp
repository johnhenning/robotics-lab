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
    }

  public:
    PayloadEstimator(Model stock, Model heavy)
        : stock_(std::move(stock)), heavy_(std::move(heavy)), metrics_("humanoid", stock_.get()),
          data_(allocate(stock_.get())) {
        const robotics_sim::BodyMetrics loaded("humanoid", heavy_.get());
        if (loaded.frame_skip() != metrics_.frame_skip() ||
            std::abs(mj_getTotalmass(heavy_.get()) / mj_getTotalmass(stock_.get()) - 1.1) > 1e-9)
            throw std::invalid_argument("Expected stock and ten-percent-load reference models");
    }

    float gain() const { return gain_; }
    std::optional<double> estimate() const { return estimate_; }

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
