"""Deterministic inner-loop controller (TDD §2, §6). No LLM in this path.

- heading -> rudder: error computed from the HEADING INDICATOR, not GPS track.
  That is the skill being modelled (source checklist step 11); GPS track would
  quietly train the wrong thing.
- roll -> aileron: wings level (target roll 0) unless a bank is commanded later.
- pitch -> elevator: active once a target_pitch setpoint exists (post-rotation).
- airspeed -> pitch trim (slow outer loop): if target_airspeed is set, nudge the
  pitch target to hold it (fly pitch for Vy).
"""

from __future__ import annotations

from .actuation import Actuator
from .state import Telemetry


def _angle_diff(a: float, b: float) -> float:
    d = (a - b) % 360.0
    return d - 360.0 if d > 180.0 else d


class PID:
    def __init__(self, kp: float, ki: float, kd: float, out_min: float, out_max: float):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max = out_min, out_max
        self.integral = 0.0
        self.prev_error: float | None = None

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_error = None

    def update(self, error: float, dt: float) -> float:
        self.integral += error * dt
        deriv = 0.0 if self.prev_error is None else (error - self.prev_error) / dt
        self.prev_error = error
        out = self.kp * error + self.ki * self.integral + self.kd * deriv
        if out >= self.out_max:
            out = self.out_max
            self.integral -= error * dt  # anti-windup: don't accumulate past saturation
        elif out <= self.out_min:
            out = self.out_min
            self.integral -= error * dt
        return out


class InnerLoop:
    def __init__(self, actuator: Actuator):
        self.actuator = actuator
        self.heading_pid = PID(kp=0.08, ki=0.02, kd=0.05, out_min=-1.0, out_max=1.0)
        self.roll_pid = PID(kp=0.06, ki=0.0, kd=0.02, out_min=-1.0, out_max=1.0)
        self.pitch_pid = PID(kp=0.05, ki=0.01, kd=0.03, out_min=-0.6, out_max=0.8)
        self.speed_pid = PID(kp=0.15, ki=0.02, kd=0.0, out_min=-4.0, out_max=4.0)
        self._base_pitch_target: float | None = None

    def tick(self, tel: Telemetry, dt: float) -> None:
        c = self.actuator.controls
        sp = self.actuator.setpoints

        tgt_hdg = sp["target_heading"]
        if tgt_hdg is not None:
            # HI is primary (TDD §6): error from heading_indicator
            err = _angle_diff(tgt_hdg, tel.heading_indicator)
            c.rudder = self.heading_pid.update(err, dt)
            c.aileron = self.roll_pid.update(0.0 - tel.roll_deg, dt)
        # no target_heading: loop disengaged, leave rudder/aileron to the pilot
        # (required for the preflight control sweep self-test)

        tgt_pitch = sp["target_pitch"]
        tgt_speed = sp["target_airspeed"]
        if tgt_speed is not None and tgt_pitch is not None:
            # slow outer loop: too fast -> pitch up, too slow -> pitch down
            trim = self.speed_pid.update(tel.ias_kt - tgt_speed, dt)
            tgt_pitch = tgt_pitch + trim
        if tgt_pitch is not None:
            c.elevator = self.pitch_pid.update(tgt_pitch - tel.pitch_deg, dt)
        # no target_pitch: leave elevator wherever the pilot put it
