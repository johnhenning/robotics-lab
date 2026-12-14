"""Order simulated requests, manual overrides and final scan limits in one place."""

from collections import deque
from collections.abc import Callable
from dataclasses import asdict
from math import hypot
from typing import Any

type Pair = tuple[float, float]
_ZERO = (0.0, 0.0)


def validate_workflow(safety: str, reasoning: str, paced: bool = False) -> None:
    if safety not in ("legacy", "supervised") or reasoning not in (
        "baseline",
        "agent",
        "apple",
        "model",
    ):
        raise ValueError("Unknown warehouse workflow")
    if reasoning != "baseline" and safety != "supervised":
        raise ValueError("Agent decisions require supervised safety")
    if reasoning in ("apple", "model") and paced:
        raise ValueError("Language model calls require offline execution")


class CommandGate:
    """Use one gate per episode. Inputs are from the last observed simulation tick."""

    def __init__(self, delay: int, supervisor: Callable[..., Any] | None) -> None:
        self._queue: deque[tuple[int, Pair]] = deque([(-1, _ZERO)] * delay)
        self._supervise = supervisor

    def apply(
        self,
        stamp_ns: int,
        action: Pair,
        scan: list[Pair],
        *,
        manual: Pair | None = None,
        edited: bool = False,
        veto: bool = False,
        initial: bool = False,
    ) -> dict[str, Any]:
        request = _ZERO
        issued = stamp_ns
        source = "initial"
        if not initial:
            self._queue.append((stamp_ns, action))
            issued, request = self._queue.popleft()
            source = "controller"
            if manual is not None:
                source, issued, request = "manual", stamp_ns, manual
        age = 0 if issued == -1 else stamp_ns - issued
        speed = hypot(*request)
        audit = dict(source=source, request=request, age_ns=age, requested_mps=speed)
        if self._supervise is None:
            return dict(
                **audit,
                mode="legacy",
                reason="legacy",
                gap_m=None,
                velocity=request,
                target_mps=speed,
            )
        # Geometry edits invalidate the last scan. Discard queued motion on a veto
        # or override so a subsequent tick cannot resume an obsolete command.
        if edited or veto or manual is not None:
            self._queue = deque([(-1, _ZERO)] * len(self._queue))
        if edited or (veto and manual is None and speed):
            return dict(
                **audit,
                mode="supervised",
                reason="scene-edit" if edited else "veto",
                gap_m=None,
                velocity=_ZERO,
                target_mps=0.0,
            )
        result = self._supervise(request, scan, age)
        return dict(asdict(result), mode="supervised", source=source, request=request)
