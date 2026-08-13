"""Sim adapter interface (TDD §8).

The adapter is the ONLY module that knows sim-specific names (datarefs,
SimConnect vars, mock internals). Everything above speaks state.Telemetry
and state.Controls.
"""

from __future__ import annotations

from abc import ABC, abstractmethod

from ..state import Controls, Telemetry


class SimAdapter(ABC):
    @abstractmethod
    def connect(self) -> None: ...

    @abstractmethod
    def close(self) -> None: ...

    @abstractmethod
    def read(self) -> Telemetry:
        """Snapshot of the most recent frame. Never blocks on I/O."""

    @abstractmethod
    def write_controls(self, controls: Controls) -> None:
        """Push the full commanded control state for this tick."""

    @abstractmethod
    def step(self, dt: float) -> None:
        """Advance sim time by dt. Mock: integrate physics. Real sim: pace
        to wall clock (the sim advances itself)."""
