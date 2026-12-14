#include <warehouse/task.hpp>

#include <cassert>

int main() {
    warehouse::Task task;
    auto first = task.tick(0, false, "arrived");
    assert(first.action == "relocalize" && !first.previous_action && first.recovery_ticks == 1);
    assert(first.next_target == "goal" && first.target == "goal" && first.status == "running");
    auto blocked = task.tick(100, true, "detour");
    assert(blocked.action == "replan" && blocked.previous_action == "relocalize");
    assert(blocked.stamp_ns == 100 && blocked.recovery_ticks == 2);
    for (int ns : {-1, 99, 100}) {
        try {
            task.tick(ns, true, "continue");
            assert(false);
        } catch (const std::invalid_argument&) {
        }
    }
    int ns = 101;
    for (auto decision : {"yield", "brake", "hold"})
        assert(task.tick(ns++, true, decision).action == "observe");
    auto progress = task.tick(ns++, true, "clear_lane");
    assert(progress.action == "continue" && progress.recovery_ticks == 0);
    assert(task.tick(ns++, true, "yield").recovery_ticks == 1);
    auto done = task.tick(ns++, true, "arrived");
    assert(done.action == "complete" && done.previous_action == "observe");
    assert(!done.next_target && done.status == "success" && done.recovery_ticks == 0);
    try {
        task.tick(ns, true, "continue");
        assert(false);
    } catch (const std::runtime_error&) {
    }
    task.reset();
    for (int i = 0; i <= 540; ++i) {
        auto row = task.tick(i, false, "relocalize");
        assert(row.recovery_ticks == i + 1 && row.status == "running");
    }
    auto aborted = task.tick(541, true, "hold");
    assert(aborted.action == "abort" && !aborted.next_target && aborted.status == "failure");
    assert(aborted.recovery_ticks == 541);
}
