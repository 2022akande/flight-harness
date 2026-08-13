"""Briefing and aircraft profile loaders (TDD §5).

The briefing is human-authored per run; the aircraft profile carries POH data.
Both are plain YAML validated here at load so failures happen before engine start.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import yaml


class BriefingError(ValueError):
    pass


@dataclass
class Runway:
    ident: str
    heading_mag: float
    length_ft: float


@dataclass
class Airport:
    icao: str
    field_elev_ft: float
    runway: Runway
    altimeter_inhg: float
    oat_c: float
    wind_dir_mag: float
    wind_kt: float


@dataclass
class Loading:
    gross_weight_lb: float
    cg_in: float
    takeoff_trim: float


@dataclass
class Performance:
    abort_point_ft_remaining: float
    flaps_takeoff: float


@dataclass
class Briefing:
    aircraft: str
    airport: Airport
    loading: Loading
    performance: Performance
    clearance_type: str  # "towered" | "ctaf"

    def resolve(self, ref: str):
        """Resolve an '@briefing.a.b.c' reference from checklist YAML."""
        node = self
        for part in ref.removeprefix("@briefing.").split("."):
            node = getattr(node, part)
        return node


@dataclass
class GreenArc:
    min: float
    max: float

    def contains(self, v: float) -> bool:
        return self.min <= v <= self.max


@dataclass
class AircraftProfile:
    name: str
    gear: str  # "fixed" | "retractable"
    vr: float
    vx: float
    vy: float
    green_arcs: dict[str, GreenArc]
    full_rich_below_density_alt_ft: float

    @property
    def retractable(self) -> bool:
        return self.gear == "retractable"


def _require(d: dict, key: str, ctx: str):
    if key not in d:
        raise BriefingError(f"{ctx}: missing required key '{key}'")
    return d[key]


def load_briefing(path: str | Path) -> Briefing:
    raw = yaml.safe_load(Path(path).read_text())
    apt = _require(raw, "airport", "briefing")
    rwy = _require(apt, "runway", "briefing.airport")
    wind = apt.get("wind", {"dir_mag": 0, "kt": 0})
    clearance = _require(raw, "clearance", "briefing")
    ctype = _require(clearance, "type", "briefing.clearance")
    if ctype not in ("towered", "ctaf"):
        raise BriefingError(f"clearance.type must be towered|ctaf, got {ctype!r}")
    perf = _require(raw, "performance", "briefing")
    load = _require(raw, "loading", "briefing")
    return Briefing(
        aircraft=_require(raw, "aircraft", "briefing"),
        airport=Airport(
            icao=_require(apt, "icao", "airport"),
            field_elev_ft=float(_require(apt, "field_elev_ft", "airport")),
            runway=Runway(
                ident=str(_require(rwy, "ident", "runway")),
                heading_mag=float(_require(rwy, "heading_mag", "runway")),
                length_ft=float(_require(rwy, "length_ft", "runway")),
            ),
            altimeter_inhg=float(_require(apt, "altimeter_inhg", "airport")),
            oat_c=float(_require(apt, "oat_c", "airport")),
            wind_dir_mag=float(wind.get("dir_mag", 0)),
            wind_kt=float(wind.get("kt", 0)),
        ),
        loading=Loading(
            gross_weight_lb=float(_require(load, "gross_weight_lb", "loading")),
            cg_in=float(_require(load, "cg_in", "loading")),
            takeoff_trim=float(_require(load, "takeoff_trim", "loading")),
        ),
        performance=Performance(
            abort_point_ft_remaining=float(
                _require(perf, "abort_point_ft_remaining", "performance")
            ),
            flaps_takeoff=float(_require(perf, "flaps_takeoff", "performance")),
        ),
        clearance_type=ctype,
    )


def load_aircraft_profile(path: str | Path) -> AircraftProfile:
    raw = yaml.safe_load(Path(path).read_text())
    gear = _require(raw, "gear", "aircraft")
    if gear not in ("fixed", "retractable"):
        raise BriefingError(f"gear must be fixed|retractable, got {gear!r}")
    v = _require(raw, "v_speeds_kias", "aircraft")
    arcs = {
        k: GreenArc(min=float(a["min"]), max=float(a["max"]))
        for k, a in _require(raw, "green_arcs", "aircraft").items()
    }
    return AircraftProfile(
        name=raw.get("name", Path(path).stem),
        gear=gear,
        vr=float(_require(v, "vr", "v_speeds")),
        vx=float(_require(v, "vx", "v_speeds")),
        vy=float(_require(v, "vy", "v_speeds")),
        green_arcs=arcs,
        full_rich_below_density_alt_ft=float(
            _require(raw, "mixture_rule", "aircraft")["full_rich_below_density_alt_ft"]
        ),
    )


def density_altitude_ft(field_elev_ft: float, altimeter_inhg: float, oat_c: float) -> float:
    """Standard approximation: pressure altitude + 120 ft per °C above ISA."""
    pressure_alt = field_elev_ft + (29.92 - altimeter_inhg) * 1000.0
    isa_temp_c = 15.0 - 2.0 * (field_elev_ft / 1000.0)
    return pressure_alt + 120.0 * (oat_c - isa_temp_c)
