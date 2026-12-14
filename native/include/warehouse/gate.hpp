#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#if __has_include(<robotics_safety/planar.hpp>)
#include <robotics_safety/planar.hpp>
#endif

namespace warehouse {
using Velocity = std::pair<double, double>;
using Ray = std::array<double, 2>;

struct Audit {
    Velocity request{}, velocity{};
    std::string mode, source = "initial", reason;
    std::optional<double> gap_m;
    double requested_mps{}, target_mps{};
    std::int64_t age_ns{};
};

// Compute the next command from the current scan, before leaving the native
// loop. An explicit operator intervention can supersede it before physics.
class Gate {
    struct Pending {
        std::int64_t stamp = -1;
        Velocity action{};
    };
    bool supervised_;
    std::deque<Pending> queue_;
    std::vector<Ray> scan_;
    Audit audit_;
    bool veto_ = false;
    bool edited_ = false;

    void evaluate(bool edited) {
        auto& a = audit_;
        a.requested_mps = std::hypot(a.request.first, a.request.second);
        a.gap_m.reset();
        if (!supervised_) {
            a.velocity = a.request;
            a.target_mps = a.requested_mps;
            a.reason = "legacy";
            return;
        }
        if (edited || veto_ || a.source == "manual")
            queue_.assign(queue_.size(), Pending{});
        if (edited || (veto_ && a.source != "manual" && a.requested_mps > 0)) {
            a.reason = edited ? "scene-edit" : "veto";
            a.velocity = {};
            a.target_mps = 0;
            return;
        }
#if __has_include(<robotics_safety/planar.hpp>)
        const auto result = robotics_safety::supervise({a.request.first, a.request.second},
                                                       scan_, a.age_ns);
        a.velocity = {result.velocity[0], result.velocity[1]};
        a.target_mps = result.target_mps;
        a.requested_mps = result.requested_mps;
        a.gap_m = result.gap_m;
        a.reason = result.reason;
#else
        throw std::runtime_error("Rebuild robolab-warehouse with robotics-safety for supervision");
#endif
    }

public:
    Gate(int delay, bool supervised) : supervised_(supervised) {
        if (delay < 0 || delay > 540) throw std::invalid_argument("Invalid command delay");
        queue_.resize(delay);
        audit_.mode = supervised ? "supervised" : "legacy";
        evaluate(false);
    }

    const Audit& pending() const { return audit_; }

    void enqueue(std::int64_t ns, Velocity request, std::span<const Ray> scan, bool veto) {
        queue_.push_back({ns, request});
        const auto [issued, action] = queue_.front();
        queue_.pop_front();
        audit_.source = "controller";
        audit_.request = action;
        audit_.age_ns = issued == -1 ? 0 : ns - issued;
        scan_.assign(scan.begin(), scan.end());
        veto_ = veto;
        edited_ = false;
        evaluate(false);
    }

    void intervene(std::optional<Velocity> manual, bool edited) {
        if (manual && audit_.source != "initial") {
            const auto [x, y] = *manual;
            if (!std::isfinite(x) || !std::isfinite(y) || std::hypot(x, y) > 1.5)
                throw std::invalid_argument("Invalid manual simulation velocity");
            audit_.source = "manual";
            audit_.request = *manual;
            audit_.age_ns = 0;
        }
        edited_ |= edited;
        evaluate(edited_);
    }
};
} // namespace warehouse
