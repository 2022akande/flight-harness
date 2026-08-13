"""Normalized telemetry and control schemas (TDD §4).

Everything above the adapter layer speaks these types. Adapters translate
to/from sim-specific representations (datarefs, SimConnect vars, mock state).
"""

from __future__ import annotations

from dataclasses import dataclass, field, asdict, replace


@dataclass
class Telemetry:
    """One frame of normalized aircraft state. Units in field names or here:
    distances ft, speeds kt, vsi fpm, angles deg, temps F, pressures psi/inHg.
    """

    t: float = 0.0  # sim time, seconds since run start

    # position
    lat: float = 0.0
    lon: float = 0.0
    elev_ft: float = 0.0
    agl_ft: float = 0.0
    runway_dist_remaining_ft: float = 0.0
    centerline_dev_ft: float = 0.0

    # attitude
    pitch_deg: float = 0.0
    roll_deg: float = 0.0
    heading_true: float = 0.0
    heading_mag: float = 0.0
    heading_indicator: float = 0.0  # PRIMARY for directional control (TDD §6)

    # air
    ias_kt: float = 0.0
    tas_kt: float = 0.0
    vsi_fpm: float = 0.0
    altimeter_ft: float = 0.0
    aoa_deg: float = 0.0

    # engine
    rpm: float = 0.0
    manifold_pressure_inhg: float = 0.0
    oil_temp_f: float = 0.0
    oil_press_psi: float = 0.0
    fuel_flow_gph: float = 0.0
    cht_f: float = 0.0

    # controls (as observed, not as commanded)
    yoke_pitch: float = 0.0
    yoke_roll: float = 0.0
    rudder_pedal: float = 0.0
    aileron_deflect: float = 0.0
    elevator_deflect: float = 0.0
    rudder_deflect: float = 0.0
    flap_position: float = 0.0
    gear_position: float = 1.0  # 1.0 = down/fixed
    brake_left: float = 0.0
    brake_right: float = 0.0

    on_ground: bool = True

    def to_dict(self) -> dict:
        return asdict(self)

    def copy(self) -> "Telemetry":
        return replace(self)


# Controls the pilot (agent/sequencer) may actuate directly, all normalized 0..1
# except trim (-1..1) and gear/flaps (position). Setpoints are consumed by the
# inner loop, never written to the sim.
DIRECT_CONTROLS = {
    "throttle", "mixture", "flaps", "gear", "brakes",
    "elevator_trim", "rudder_trim",
}
SETPOINT_CONTROLS = {"target_heading", "target_pitch", "target_airspeed"}
ALL_CONTROLS = DIRECT_CONTROLS | SETPOINT_CONTROLS


@dataclass
class Controls:
    """Commanded control state written to the sim each tick."""

    throttle: float = 0.0
    mixture: float = 0.0
    flaps: float = 0.0
    gear: float = 1.0
    brakes: float = 0.0
    elevator_trim: float = 0.0
    rudder_trim: float = 0.0
    # surfaces owned by the inner loop, -1..1
    rudder: float = 0.0
    aileron: float = 0.0
    elevator: float = 0.0

    def to_dict(self) -> dict:
        return asdict(self)
