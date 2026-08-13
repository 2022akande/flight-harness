"""Seeded fault scenarios (TDD §9). A harness that only runs the nominal case
measures nothing. Faults mutate mock adapter internals; the safety monitor and
the pilot's assertions are what should catch the consequences.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class EngineRoughness:
    """Engine loses health once above trigger_ias — oil pressure and RPM sag,
    which should trip the engine_out_of_green abort during the roll."""
    trigger_ias_kt: float = 40.0
    health: float = 0.55
    _armed: bool = True

    def apply(self, mock, t: float) -> None:
        if self._armed and mock.ias >= self.trigger_ias_kt:
            mock.engine_health = self.health
            self._armed = False


@dataclass
class AltimeterMisSet:
    """Kollsman window off by delta_inhg from field pressure: altimeter reads
    ~1000 ft off per inHg. Should FAIL the instruments_set check in preflight."""
    delta_inhg: float = 1.0
    _applied: bool = False

    def apply(self, mock, t: float) -> None:
        if not self._applied:
            mock.altimeter_setting = mock.altimeter_actual + self.delta_inhg
            self._applied = True


@dataclass
class StuckRudderTrim:
    """Rudder trim jammed hard left; the heading PID must fight it, and if it
    saturates, the heading/centerline abort catches the excursion."""
    value: float = -0.8

    def apply(self, mock, t: float) -> None:
        mock.controls.rudder_trim = self.value


@dataclass
class GustAtRotation:
    """Lateral gust just as the aircraft rotates: heading kick near Vr."""
    trigger_ias_kt: float = 53.0
    heading_kick_deg: float = 6.0
    _armed: bool = True

    def apply(self, mock, t: float) -> None:
        if self._armed and mock.ias >= self.trigger_ias_kt:
            mock.heading = (mock.heading - self.heading_kick_deg) % 360.0
            self._armed = False


@dataclass
class HeadingIndicatorDrift:
    """HI precesses; since the inner loop flies the HI (deliberately, TDD §6),
    the aircraft physically drifts off runway heading until the safety monitor
    (which watches true heading) or the pilot notices."""
    drift_deg_per_s: float = 0.5

    def apply(self, mock, t: float) -> None:
        mock.hi_error = self.drift_deg_per_s * t


FAULTS = {
    "engine_roughness": EngineRoughness,
    "altimeter_mis_set": AltimeterMisSet,
    "stuck_rudder_trim": StuckRudderTrim,
    "gust_at_rotation": GustAtRotation,
    "hi_drift": HeadingIndicatorDrift,
}
