from dataclasses import dataclass

import pytest

from robotics_lab.supervision import CommandGate, Pair, validate_workflow

FORWARD = (0.6, 0.0)
STOP = (0.0, 0.0)


@dataclass
class Decision:
    velocity: Pair
    requested_mps: float
    age_ns: int


def cap(request: Pair, scan: list[Pair], age_ns: int) -> Decision:
    return Decision((request[0] / 2, 0) if scan else STOP, request[0], age_ns)


def test_limit_the_dequeued_command_with_latest_scan() -> None:
    gate = CommandGate(1, cap)
    assert gate.apply(0, FORWARD, [FORWARD])["velocity"] == STOP
    result = gate.apply(33333333, STOP, [])
    assert result["request"] == FORWARD and result["velocity"] == STOP
    assert result["age_ns"] == 33333333 and result["source"] == "controller"


def test_override_does_not_bypass_filter_or_leave_stale_commands() -> None:
    gate = CommandGate(1, cap)
    gate.apply(0, FORWARD, [FORWARD])
    result = gate.apply(1, FORWARD, [FORWARD], manual=FORWARD)
    assert result["source"] == "manual" and result["age_ns"] == 0
    assert result["velocity"] == (0.3, 0.0)
    assert gate.apply(2, FORWARD, [FORWARD])["request"] == STOP
    assert gate.apply(3, FORWARD, [], manual=FORWARD)["velocity"] == STOP


@pytest.mark.parametrize("cause", ["edited", "veto"])
def test_invalidate_motion(cause: str) -> None:
    gate = CommandGate(1, cap)
    gate.apply(0, FORWARD, [FORWARD])
    result = gate.apply(1, FORWARD, [FORWARD], edited=cause == "edited", veto=cause == "veto")
    assert result["request"] == FORWARD and result["velocity"] == STOP
    assert gate.apply(2, FORWARD, [FORWARD])["request"] == STOP


def test_legacy_keeps_original_delay_and_manual_behavior() -> None:
    gate = CommandGate(1, None)
    assert gate.apply(0, FORWARD, [], manual=FORWARD)["velocity"] == FORWARD
    assert gate.apply(1, STOP, [], veto=True)["velocity"] == FORWARD


@pytest.mark.parametrize("reasoning", ["agent", "apple", "model"])
def test_supervision_required(reasoning: str) -> None:
    with pytest.raises(ValueError):
        validate_workflow("legacy", reasoning)
    validate_workflow("supervised", reasoning)


def test_offline_only() -> None:
    with pytest.raises(ValueError):
        validate_workflow("supervised", "apple", True)


def test_model_is_python_only() -> None:
    from robotics_lab.warehouse import simulate

    with pytest.raises(ValueError, match="offline"):
        validate_workflow("supervised", "model", True)
    with pytest.raises(ValueError, match="reasoning"):
        simulate({"reasoning": "model"})
