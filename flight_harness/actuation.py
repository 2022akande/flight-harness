"""Actuator: holds commanded control state and advances ramps (TDD §4).

`actuate("throttle", 1.0, rate=0.25)` makes "advance the throttle smoothly and
continuously" one call; the ramp runs here at tick rate, not in the pilot.
Setpoints (target_heading etc.) are stored for the inner loop and never
written to the sim.
"""

from __future__ import annotations

from dataclasses import dataclass

from .state import ALL_CONTROLS, DIRECT_CONTROLS, SETPOINT_CONTROLS, Controls


class ActuationError(ValueError):
    pass


@dataclass
class _Ramp:
    target: float
    rate: float  # units per second


class Actuator:
    def __init__(self) -> None:
        self.controls = Controls()
        self.setpoints: dict[str, float | None] = {
            "target_heading": None,
            "target_pitch": None,
            "target_airspeed": None,
        }
        self._ramps: dict[str, _Ramp] = {}
        self._next_cmd_id = 1

    def actuate(self, control: str, value: float, rate: float | None = None) -> dict:
        if control not in ALL_CONTROLS:
            raise ActuationError(
                f"unknown control {control!r}; valid: {sorted(ALL_CONTROLS)}"
            )
        value = float(value)
        if control in SETPOINT_CONTROLS:
            self.setpoints[control] = value
        elif rate is not None and rate > 0:
            self._ramps[control] = _Ramp(target=value, rate=float(rate))
        else:
            self._ramps.pop(control, None)
            setattr(self.controls, control, value)
        cmd_id = self._next_cmd_id
        self._next_cmd_id += 1
        return {"command_id": cmd_id, "control": control, "value": value, "rate": rate}

    def clear_setpoint(self, name: str) -> None:
        self.setpoints[name] = None

    def tick(self, dt: float) -> None:
        done = []
        for control, ramp in self._ramps.items():
            current = getattr(self.controls, control)
            delta = ramp.target - current
            step = ramp.rate * dt
            if abs(delta) <= step:
                setattr(self.controls, control, ramp.target)
                done.append(control)
            else:
                setattr(self.controls, control, current + step * (1 if delta > 0 else -1))
        for control in done:
            del self._ramps[control]

    def ramping(self, control: str) -> bool:
        return control in self._ramps


assert DIRECT_CONTROLS  # imported for docs/introspection; silence linters
