"""Safety monitor (TDD §7). Runs every tick, deterministic, preempts the agent.

The agent never executes aborts — it is informed after the fact and may
request one, which is honored immediately.
"""

from __future__ import annotations

from dataclasses import dataclass

from .briefing import AircraftProfile, Briefing
from .state import Telemetry

# telemetry field per green-arc name in the aircraft profile
ARC_FIELDS = {
    "rpm": "rpm",
    "oil_temp_f": "oil_temp_f",
    "oil_press_psi": "oil_press_psi",
    "manifold_pressure_inhg": "manifold_pressure_inhg",
}


@dataclass
class AbortReason:
    code: str
    detail: str
    snapshot: dict


class SafetyMonitor:
    def __init__(self, briefing: Briefing, profile: AircraftProfile):
        self.briefing = briefing
        self.profile = profile
        self.max_centerline_dev_ft = 25.0
        self.max_heading_err_deg = 10.0
        self.airspeed_alive_deadline_s = 8.0
        self._full_throttle_since: float | None = None

    def check(self, tel: Telemetry, phase: str, throttle_cmd: float) -> AbortReason | None:
        if phase not in ("ROLL", "ROLL_CHECK"):
            self._full_throttle_since = None
            return None

        rwy = self.briefing.airport.runway
        vr = self.profile.vr

        if tel.runway_dist_remaining_ft < self.briefing.performance.abort_point_ft_remaining \
                and tel.ias_kt < vr:
            return self._abort("abort_point", f"{tel.ias_kt:.0f} kt at abort point, Vr={vr}", tel)

        # engine green arcs apply once at takeoff power; partial-power RPM below
        # the arc is normal and must not trip an abort
        if throttle_cmd >= 0.95:
            if self._full_throttle_since is None:
                self._full_throttle_since = tel.t
            for arc_name, arc in self.profile.green_arcs.items():
                field_name = ARC_FIELDS.get(arc_name)
                if field_name is None:
                    continue
                v = getattr(tel, field_name)
                if not arc.contains(v):
                    return self._abort(
                        "engine_out_of_green",
                        f"{arc_name}={v:.0f} outside [{arc.min}, {arc.max}]",
                        tel,
                    )
            elapsed = tel.t - self._full_throttle_since
            if elapsed > self.airspeed_alive_deadline_s and tel.ias_kt < 15.0:
                return self._abort(
                    "airspeed_not_alive",
                    f"ias {tel.ias_kt:.0f} kt {elapsed:.0f}s after full throttle",
                    tel,
                )

        if abs(tel.centerline_dev_ft) > self.max_centerline_dev_ft:
            return self._abort(
                "centerline_deviation", f"{tel.centerline_dev_ft:+.0f} ft", tel
            )

        hdg_err = (tel.heading_mag - rwy.heading_mag + 180.0) % 360.0 - 180.0
        if abs(hdg_err) > self.max_heading_err_deg:
            return self._abort("heading_deviation", f"{hdg_err:+.0f} deg off runway heading", tel)

        return None

    def _abort(self, code: str, detail: str, tel: Telemetry) -> AbortReason:
        return AbortReason(code=code, detail=detail, snapshot=tel.to_dict())
