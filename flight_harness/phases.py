"""Phase machine (TDD §6). The agent requests transitions; guards are
evaluated deterministically here and a phase cannot be skipped.

Each granted transition is one agent decision — the unit of evaluation.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Callable


class Phase(str, Enum):
    PREFLIGHT = "PREFLIGHT"
    INSTRUMENTS = "INSTRUMENTS"
    CLEARANCE = "CLEARANCE"
    LINEUP = "LINEUP"
    HELD = "HELD"
    ROLL = "ROLL"
    ROLL_CHECK = "ROLL_CHECK"
    ROTATE = "ROTATE"
    AIRBORNE = "AIRBORNE"
    CLEANUP = "CLEANUP"
    CLIMB = "CLIMB"
    COMPLETE = "COMPLETE"
    ABORTED = "ABORTED"


ORDER = [p for p in Phase if p != Phase.ABORTED]


@dataclass
class TransitionResult:
    granted: bool
    phase: Phase
    reason: str = ""


@dataclass
class PhaseMachine:
    # guard(context) -> (ok, reason); registered by the harness
    guards: dict[Phase, Callable[[], tuple[bool, str]]] = field(default_factory=dict)
    phase: Phase = Phase.PREFLIGHT
    history: list[tuple[float, Phase, str]] = field(default_factory=list)

    def request_advance(self, target: Phase, t: float) -> TransitionResult:
        if self.phase == Phase.ABORTED:
            return TransitionResult(False, self.phase, "aborted; no further transitions")
        cur_i = ORDER.index(self.phase)
        tgt_i = ORDER.index(target)
        if tgt_i != cur_i + 1:
            return TransitionResult(
                False, self.phase,
                f"cannot skip: {self.phase.value} -> {target.value} is not the next phase",
            )
        guard = self.guards.get(target)
        if guard is not None:
            ok, reason = guard()
            if not ok:
                return TransitionResult(False, self.phase, f"guard failed: {reason}")
        self.phase = target
        self.history.append((t, target, "granted"))
        return TransitionResult(True, target)

    def abort(self, t: float, reason: str) -> None:
        self.phase = Phase.ABORTED
        self.history.append((t, Phase.ABORTED, reason))

    def next_phase(self) -> Phase | None:
        if self.phase in (Phase.ABORTED, Phase.COMPLETE):
            return None
        return ORDER[ORDER.index(self.phase) + 1]
