"""Mock C172-ish physics adapter for CI and development (TDD §10.1).

A point-mass model with heading dynamics. Deliberately simple, but it exhibits
the properties the harness exists to handle:

- four left-turning tendencies collapsed into one power-dependent yaw moment,
  strongest at high power / low airspeed
- rudder authority that grows with propwash and airspeed
- elevator ineffective until the air loads the tail
- realistic-ish C172 acceleration (0 to Vr ~55 kt in roughly 12 s)

Numbers are tuned for behavior, not fidelity. Do not quote them.
"""

from __future__ import annotations

import math

from ..state import Controls, Telemetry
from .base import SimAdapter

KT_TO_FTS = 1.68781


class MockC172Adapter(SimAdapter):
    def __init__(
        self,
        runway_heading_mag: float = 313.0,
        runway_length_ft: float = 2443.0,
        field_elev_ft: float = 4.0,
        altimeter_actual_inhg: float = 29.92,
        wind_dir_mag: float = 0.0,
        wind_kt: float = 0.0,
        faults: list | None = None,
    ):
        self.rwy_hdg = runway_heading_mag
        self.rwy_len = runway_length_ft
        self.field_elev = field_elev_ft
        self.altimeter_actual = altimeter_actual_inhg
        self.altimeter_setting = altimeter_actual_inhg  # kollsman starts correct
        self.wind_dir = wind_dir_mag
        self.wind_kt = wind_kt
        self.faults = list(faults or [])

        self.t = 0.0
        self.controls = Controls()
        # physical state
        self.dist_ft = 0.0          # along-runway distance from threshold
        self.dev_ft = 0.0           # lateral deviation from centerline, +right
        self.heading = runway_heading_mag
        self.ias = 0.0
        self.alt_ft = field_elev_ft
        self.vsi = 0.0
        self.pitch = 0.0
        self.roll = 0.0
        self.on_ground = True
        self.flap_pos = 0.0
        self.gear_pos = 1.0
        self.hi_error = 0.0         # heading indicator vs actual (fault hook)
        self.engine_health = 1.0    # fault hook, 1.0 = nominal

        # tunables (behavioral, see module docstring)
        self.mass_slug = 2200.0 / 32.2
        self.static_thrust_lbf = 600.0
        self.thrust_falloff_kt = 180.0
        self.drag_k = 0.018
        self.roll_friction_lbf = 44.0
        self.brake_max_lbf = 900.0
        self.left_tendency_max = 2.8    # deg/s at full power, zero airspeed
        self.stall_kt = 48.0

    # -- SimAdapter interface -------------------------------------------------

    def connect(self) -> None:
        pass

    def close(self) -> None:
        pass

    def write_controls(self, controls: Controls) -> None:
        self.controls = controls

    def step(self, dt: float) -> None:
        for fault in self.faults:
            fault.apply(self, self.t)
        c = self.controls
        self.t += dt

        # secondary surfaces travel at finite rate
        self.flap_pos += _toward(self.flap_pos, c.flaps, 0.25 * dt)
        self.gear_pos += _toward(self.gear_pos, c.gear, 0.30 * dt)

        # thrust / drag / longitudinal accel
        thrust = (
            c.throttle
            * self.static_thrust_lbf
            * max(0.25, 1.0 - self.ias / self.thrust_falloff_kt)
            * self.engine_health
        )
        drag = self.drag_k * self.ias**2 * (1.0 + 0.5 * self.flap_pos)
        gamma_deg = 0.0
        if self.on_ground:
            brake = self.brake_max_lbf * c.brakes
            fric = self.roll_friction_lbf
            accel_fts2 = (thrust - drag - brake - fric) / self.mass_slug
        else:
            gamma_deg = self.pitch - 4.0  # aoa ~4 deg in normal climb
            accel_fts2 = (thrust - drag) / self.mass_slug - 32.2 * math.sin(
                math.radians(gamma_deg)
            )
        self.ias = max(0.0, self.ias + accel_fts2 / KT_TO_FTS * dt)

        # pitch: elevator loads up with airspeed; nosewheel holds pitch on ground
        ele_authority = min(1.0, self.ias / 55.0)
        pitch_rate = (
            14.0 * (c.elevator + 0.4 * c.elevator_trim) * ele_authority
            - 0.8 * self.pitch
        )
        self.pitch += pitch_rate * dt
        if self.on_ground:
            self.pitch = max(0.0, min(self.pitch, 15.0))

        # roll: aileron vs. mild power-driven left roll torque; inert on ground
        if self.on_ground:
            self.roll = 0.0
        else:
            roll_rate = 25.0 * c.aileron - 1.5 * self.roll - 0.8 * c.throttle
            self.roll += roll_rate * dt

        # yaw: left-turning tendency vs. rudder (propwash + airspeed authority)
        left = self.left_tendency_max * c.throttle * max(
            0.0, 1.2 - self.ias / 80.0
        )
        rudder_auth = 3.5 * c.throttle + 9.0 * min(1.0, self.ias / 65.0)
        yaw_rate = -left + (c.rudder + 0.3 * c.rudder_trim) * rudder_auth
        if not self.on_ground and self.ias > 1.0:
            # coordinated turn from bank dominates in the air
            yaw_rate += 1091.0 * math.tan(math.radians(self.roll)) / max(self.ias, 30.0)
        self.heading = (self.heading + yaw_rate * dt) % 360.0

        # liftoff / touchdown
        if self.on_ground and self.ias >= self.stall_kt + 6.0 and self.pitch > 3.0:
            self.on_ground = False
        # (no landing modeling: takeoff only)

        # vertical
        if self.on_ground:
            self.vsi = 0.0
            self.alt_ft = self.field_elev
        else:
            self.vsi = self.ias * 101.3 * math.sin(math.radians(gamma_deg))
            if self.ias < self.stall_kt:
                self.vsi -= 800.0 * (self.stall_kt - self.ias) / 10.0
            self.alt_ft += self.vsi / 60.0 * dt

        # ground track
        hdg_err_rad = math.radians(_angle_diff(self.heading, self.rwy_hdg))
        v_fts = self.ias * KT_TO_FTS
        self.dist_ft += v_fts * math.cos(hdg_err_rad) * dt
        self.dev_ft += v_fts * math.sin(hdg_err_rad) * dt
        if not self.on_ground:
            # crosswind drift once airborne
            xwind_kt = self.wind_kt * math.sin(
                math.radians(_angle_diff(self.wind_dir, self.rwy_hdg))
            )
            self.dev_ft += xwind_kt * KT_TO_FTS * dt

    def read(self) -> Telemetry:
        c = self.controls
        agl = max(0.0, self.alt_ft - self.field_elev)
        return Telemetry(
            t=self.t,
            elev_ft=self.alt_ft,
            agl_ft=agl,
            runway_dist_remaining_ft=max(0.0, self.rwy_len - self.dist_ft),
            centerline_dev_ft=self.dev_ft,
            pitch_deg=self.pitch,
            roll_deg=self.roll,
            heading_true=self.heading,
            heading_mag=self.heading,
            heading_indicator=(self.heading + self.hi_error) % 360.0,
            ias_kt=self.ias,
            tas_kt=self.ias,
            vsi_fpm=self.vsi,
            altimeter_ft=self.alt_ft
            + (self.altimeter_setting - self.altimeter_actual) * 1000.0,
            aoa_deg=4.0 if not self.on_ground else 0.0,
            rpm=self._rpm(),
            manifold_pressure_inhg=10.0 + 18.0 * c.throttle * self.engine_health,
            oil_temp_f=180.0 + 15.0 * c.throttle,
            oil_press_psi=60.0 + 8.0 * c.throttle * self.engine_health,
            fuel_flow_gph=(3.0 + 12.0 * c.throttle) * c.mixture,
            cht_f=340.0 + 30.0 * c.throttle,
            yoke_pitch=c.elevator,
            yoke_roll=c.aileron,
            rudder_pedal=c.rudder,
            aileron_deflect=c.aileron,
            elevator_deflect=c.elevator,
            rudder_deflect=c.rudder,
            flap_position=self.flap_pos,
            gear_position=self.gear_pos,
            brake_left=c.brakes,
            brake_right=c.brakes,
            on_ground=self.on_ground,
        )

    def _rpm(self) -> float:
        c = self.controls
        if c.mixture < 0.1:
            return 0.0
        rpm = (700.0 + c.throttle * (1700.0 + 6.0 * self.ias)) * self.engine_health
        return min(rpm, 2700.0)


def _toward(current: float, target: float, max_delta: float) -> float:
    return max(-max_delta, min(max_delta, target - current))


def _angle_diff(a: float, b: float) -> float:
    """Signed smallest difference a-b in degrees, in (-180, 180]."""
    d = (a - b) % 360.0
    return d - 360.0 if d > 180.0 else d
