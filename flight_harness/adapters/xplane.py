"""X-Plane 12 UDP adapter (TDD §8).

Speaks the native RREF (subscribe) / DREF (write) protocol on port 49000.
This module is the only place dataref strings appear.

Untested against a live sim in this repo so far; the protocol framing follows
the X-Plane 12 UDP reference. Run tools/xplane_smoke.py with the sim up
before trusting it.
"""

from __future__ import annotations

import math
import socket
import struct
import threading

from ..state import Controls, Telemetry
from .base import SimAdapter

FT_PER_M = 3.28084

# index -> (dataref, telemetry field, scale)
RREFS: list[tuple[str, str, float]] = [
    ("sim/flightmodel/position/latitude", "lat", 1.0),
    ("sim/flightmodel/position/longitude", "lon", 1.0),
    ("sim/flightmodel/position/elevation", "elev_ft", FT_PER_M),
    ("sim/flightmodel/position/y_agl", "agl_ft", FT_PER_M),
    ("sim/flightmodel/position/theta", "pitch_deg", 1.0),
    ("sim/flightmodel/position/phi", "roll_deg", 1.0),
    ("sim/flightmodel/position/psi", "heading_true", 1.0),
    ("sim/flightmodel/position/mag_psi", "heading_mag", 1.0),
    ("sim/cockpit/gyros/psi_ind_degm", "heading_indicator", 1.0),
    ("sim/flightmodel/position/indicated_airspeed", "ias_kt", 1.0),
    ("sim/flightmodel/position/true_airspeed", "tas_kt", 1.94384),  # m/s -> kt
    ("sim/cockpit2/gauges/indicators/vvi_fpm_pilot", "vsi_fpm", 1.0),
    ("sim/cockpit2/gauges/indicators/altitude_ft_pilot", "altimeter_ft", 1.0),
    ("sim/flightmodel/position/alpha", "aoa_deg", 1.0),
    ("sim/cockpit2/engine/indicators/engine_speed_rpm[0]", "rpm", 1.0),
    ("sim/cockpit2/engine/indicators/MPR_in_hg[0]", "manifold_pressure_inhg", 1.0),
    ("sim/cockpit2/engine/indicators/oil_temperature_deg_C[0]", "oil_temp_f", 1.0),
    ("sim/cockpit2/engine/indicators/oil_pressure_psi[0]", "oil_press_psi", 1.0),
    ("sim/cockpit2/engine/indicators/fuel_flow_kg_sec[0]", "fuel_flow_gph", 1.0),
    ("sim/cockpit2/engine/indicators/CHT_deg_C[0]", "cht_f", 1.0),
    ("sim/flightmodel2/controls/flap_handle_deploy_ratio", "flap_position", 1.0),
    ("sim/cockpit2/controls/gear_handle_down", "gear_position", 1.0),
    ("sim/flightmodel/failures/onground_any", "on_ground", 1.0),
]

WRITE_DREFS: dict[str, str] = {
    "throttle": "sim/cockpit2/engine/actuators/throttle_ratio_all",
    "mixture": "sim/cockpit2/engine/actuators/mixture_ratio_all",
    "flaps": "sim/cockpit2/controls/flap_ratio",
    "gear": "sim/cockpit2/controls/gear_handle_down",
    "brakes": "sim/cockpit2/controls/parking_brake_ratio",
    "elevator_trim": "sim/cockpit2/controls/elevator_trim",
    "rudder_trim": "sim/cockpit2/controls/rudder_trim",
    "rudder": "sim/cockpit2/controls/yoke_heading_ratio",
    "aileron": "sim/cockpit2/controls/yoke_roll_ratio",
    "elevator": "sim/cockpit2/controls/yoke_pitch_ratio",
}


class XPlaneAdapter(SimAdapter):
    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 49000,
        hz: int = 50,
        runway_threshold: tuple[float, float] | None = None,  # (lat, lon)
        runway_heading_true: float = 0.0,
        runway_length_ft: float = 0.0,
    ):
        self.addr = (host, port)
        self.hz = hz
        self.rwy_threshold = runway_threshold
        self.rwy_hdg_true = runway_heading_true
        self.rwy_len = runway_length_ft
        self.sock: socket.socket | None = None
        self._latest = Telemetry()
        self._lock = threading.Lock()
        self._rx_thread: threading.Thread | None = None
        self._running = False

    def connect(self) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", 0))
        self.sock.settimeout(2.0)
        for idx, (dataref, _, _) in enumerate(RREFS):
            msg = struct.pack("<4sxii400s", b"RREF", self.hz, idx, dataref.encode())
            self.sock.sendto(msg, self.addr)
        self._running = True
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()

    def close(self) -> None:
        self._running = False
        if self.sock:
            # unsubscribe: rate 0
            for idx, (dataref, _, _) in enumerate(RREFS):
                msg = struct.pack("<4sxii400s", b"RREF", 0, idx, dataref.encode())
                self.sock.sendto(msg, self.addr)
            self.sock.close()
            self.sock = None

    def _rx_loop(self) -> None:
        while self._running and self.sock:
            try:
                data, _ = self.sock.recvfrom(4096)
            except (socket.timeout, OSError):
                continue
            if not data.startswith(b"RREF"):
                continue
            with self._lock:
                tel = self._latest
                for off in range(5, len(data) - 7, 8):
                    idx, val = struct.unpack_from("<if", data, off)
                    if 0 <= idx < len(RREFS):
                        _, field_name, scale = RREFS[idx]
                        if field_name == "on_ground":
                            tel.on_ground = val > 0.5
                        else:
                            setattr(tel, field_name, val * scale)
                self._derive(tel)

    def _derive(self, tel: Telemetry) -> None:
        """centerline_dev_ft and runway_dist_remaining_ft are not datarefs
        (TDD §8); compute from position vs. runway geometry."""
        if not self.rwy_threshold:
            return
        lat0, lon0 = self.rwy_threshold
        north_ft = (tel.lat - lat0) * 364000.0
        east_ft = (tel.lon - lon0) * 364000.0 * math.cos(math.radians(lat0))
        hdg = math.radians(self.rwy_hdg_true)
        along = north_ft * math.cos(hdg) + east_ft * math.sin(hdg)
        cross = -north_ft * math.sin(hdg) + east_ft * math.cos(hdg)
        tel.centerline_dev_ft = cross
        tel.runway_dist_remaining_ft = max(0.0, self.rwy_len - along)

    def read(self) -> Telemetry:
        with self._lock:
            return self._latest.copy()

    def write_controls(self, controls: Controls) -> None:
        if not self.sock:
            return
        for control_name, dataref in WRITE_DREFS.items():
            value = getattr(controls, control_name)
            msg = struct.pack("<4sxf500s", b"DREF", float(value), dataref.encode())
            self.sock.sendto(msg, self.addr)

    def step(self, dt: float) -> None:
        # real sim advances itself; pace the harness loop to wall clock
        import time

        time.sleep(dt)
