#pragma once

#include <reasoning_lab/lookahead.hpp>

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

namespace warehouse {

struct TaskTransition {
    std::int64_t stamp_ns;
    std::optional<std::string> previous_action;
    std::string action;
    std::string target;
    std::optional<std::string> next_target;
    std::string status;
    int recovery_ticks;
};

// Diagnostic for the warehouse's single goal. It never changes the controller.
class Task {
    std::optional<TaskTransition> last_;
    int budget_;

public:
    // Include tick zero in the default 18-second, 30 Hz episode.
    explicit Task(int max_recovery_ticks = 18 * 30 + 1) : budget_(max_recovery_ticks) {
        if (budget_ < 0) throw std::invalid_argument("Expected nonnegative recovery budget");
    }

    void reset() { last_.reset(); }

    TaskTransition tick(std::int64_t ns, bool localized, std::string_view decision) {
        if (last_ && !last_->next_target)
            throw std::runtime_error("Task ended, reset before ticking again");
        if (ns < 0 || (last_ && ns <= last_->stamp_ns))
            throw std::invalid_argument("Need strictly increasing nanosecond timestamps");

        TaskTransition next{ns, {}, {}, "goal", "goal", "running", 0};
        if (last_) {
            next.previous_action = last_->action;
            next.recovery_ticks = last_->recovery_ticks;
        }
        if (localized && decision == "arrived") {
            next.action = "complete";
            next.status = "success";
            next.next_target.reset();
            next.recovery_ticks = 0;
        } else {
            std::optional<bool> blocked;
            if (decision != "yield" && decision != "brake" && decision != "hold")
                blocked = decision == "detour";
            next.action = reasoning_lab::decide(localized, blocked);
            if (next.action == "continue") {
                next.recovery_ticks = 0;
            } else if (next.recovery_ticks >= budget_) {
                next.action = "abort";
                next.status = "failure";
                next.next_target.reset();
            } else {
                ++next.recovery_ticks;
            }
        }
        last_ = next;
        return next;
    }
};

}  // namespace warehouse
