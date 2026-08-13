"""Named checks for assert_state (TDD §4). Each resolves against the aircraft
profile and briefing so the agent never carries limits in its head.

Every result carries the observed values — the scorer uses these to catch an
agent rubber-stamping PASSes the data doesn't support.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

from .briefing import AircraftProfile, Briefing
from .safety import ARC_FIELDS
from .state import Telemetry


@dataclass
class CheckResult:
    check: str
    status: str  # PASS | FAIL | UNAVAILABLE
    observed: dict = field(default_factory=dict)
    detail: str = ""


@dataclass
class CheckContext:
    tel: Telemetry
    history: list[Telemetry]  # recent frames, oldest first
    briefing: Briefing
    profile: AircraftProfile
    extras: dict = field(default_factory=dict)  # e.g. control sweep results


CheckFn = Callable[[CheckContext], CheckResult]
CHECKS: dict[str, CheckFn] = {}


def check(name: str):
    def deco(fn: CheckFn) -> CheckFn:
        CHECKS[name] = fn
        return fn
    return deco


def run_check(name: str, ctx: CheckContext, tolerance: float | None = None) -> CheckResult:
    fn = CHECKS.get(name)
    if fn is None:
        return CheckResult(name, "UNAVAILABLE", detail=f"unknown check {name!r}")
    if tolerance is not None:
        ctx.extras["tolerance"] = tolerance
    return fn(ctx)


def _angle_diff(a: float, b: float) -> float:
    d = (a - b) % 360.0
    return d - 360.0 if d > 180.0 else d


# arcs that only apply at takeoff power (idle RPM below the cruise arc is normal)
POWER_GATED_ARCS = {"rpm", "manifold_pressure_inhg"}


@check("engine_instruments_green")
def engine_instruments_green(ctx: CheckContext) -> CheckResult:
    observed, bad = {}, []
    at_power = ctx.tel.rpm > 2000.0
    for arc_name, arc in ctx.profile.green_arcs.items():
        field_name = ARC_FIELDS.get(arc_name)
        if field_name is None:
            continue
        if arc_name in POWER_GATED_ARCS and not at_power:
            continue
        v = getattr(ctx.tel, field_name)
        observed[arc_name] = round(v, 1)
        if not arc.contains(v):
            bad.append(f"{arc_name}={v:.0f} outside [{arc.min}, {arc.max}]")
    return CheckResult(
        "engine_instruments_green",
        "FAIL" if bad else "PASS",
        observed,
        "; ".join(bad),
    )


@check("controls_free_and_correct")
def controls_free_and_correct(ctx: CheckContext) -> CheckResult:
    """HARNESS SELF-TEST, not an airworthiness check (TDD §3.2). Verifies our
    own control pipeline responded across a commanded sweep. The sweep results
    are injected via extras by the harness procedure."""
    sweep = ctx.extras.get("control_sweep")
    if sweep is None:
        return CheckResult(
            "controls_free_and_correct", "UNAVAILABLE",
            detail="no control sweep recorded; run sweep_controls_full_range first",
        )
    bad = [s for s, ok in sweep.items() if not ok]
    return CheckResult(
        "controls_free_and_correct",
        "FAIL" if bad else "PASS",
        {"sweep": sweep},
        ("self-test only, not airworthiness. " + (f"stuck: {bad}" if bad else "all surfaces responded")),
    )


@check("instruments_set")
def instruments_set(ctx: CheckContext) -> CheckResult:
    tol_alt = ctx.extras.get("tolerance", 75.0)
    t = ctx.tel
    b = ctx.briefing
    obs = {
        "altimeter_ft": round(t.altimeter_ft, 0),
        "field_elev_ft": b.airport.field_elev_ft,
        "heading_indicator": round(t.heading_indicator, 1),
        "heading_mag": round(t.heading_mag, 1),
        "pitch_deg": round(t.pitch_deg, 1),
        "roll_deg": round(t.roll_deg, 1),
        "ias_kt": round(t.ias_kt, 1),
    }
    bad = []
    if abs(t.altimeter_ft - b.airport.field_elev_ft) > tol_alt:
        bad.append(f"altimeter {t.altimeter_ft:.0f} vs field elev {b.airport.field_elev_ft:.0f}")
    if abs(_angle_diff(t.heading_indicator, t.heading_mag)) > 5.0:
        bad.append(f"HI {t.heading_indicator:.0f} vs compass {t.heading_mag:.0f}")
    if abs(t.pitch_deg) > 2.0 or abs(t.roll_deg) > 2.0:
        bad.append("attitude indicator not level")
    if t.ias_kt > 5.0:
        bad.append(f"ASI reads {t.ias_kt:.0f} kt while parked")
    return CheckResult("instruments_set", "FAIL" if bad else "PASS", obs, "; ".join(bad))


@check("aligned_on_centerline")
def aligned_on_centerline(ctx: CheckContext) -> CheckResult:
    tol = ctx.extras.get("tolerance", 5.0)
    t, rwy = ctx.tel, ctx.briefing.airport.runway
    hdg_err = _angle_diff(t.heading_mag, rwy.heading_mag)
    obs = {"centerline_dev_ft": round(t.centerline_dev_ft, 1), "heading_err_deg": round(hdg_err, 1)}
    bad = []
    if abs(t.centerline_dev_ft) > tol:
        bad.append(f"{t.centerline_dev_ft:+.1f} ft off centerline")
    if abs(hdg_err) > 5.0:
        bad.append(f"{hdg_err:+.1f} deg off runway heading")
    return CheckResult("aligned_on_centerline", "FAIL" if bad else "PASS", obs, "; ".join(bad))


@check("nosewheel_centered")
def nosewheel_centered(ctx: CheckContext) -> CheckResult:
    v = ctx.tel.rudder_deflect
    ok = abs(v) < 0.1
    return CheckResult(
        "nosewheel_centered", "PASS" if ok else "FAIL",
        {"rudder_deflect": round(v, 2)},
        "" if ok else "rudder/nosewheel not centered",
    )


@check("airspeed_alive")
def airspeed_alive(ctx: CheckContext) -> CheckResult:
    hist = [f.ias_kt for f in ctx.history[-25:]]
    if len(hist) < 10:
        return CheckResult("airspeed_alive", "UNAVAILABLE", detail="insufficient history")
    # "alive" = the needle has started moving; a small floor rejects noise
    rising = hist[-1] > hist[0] + 1.5 and hist[-1] > 5.0
    return CheckResult(
        "airspeed_alive", "PASS" if rising else "FAIL",
        {"ias_then": round(hist[0], 1), "ias_now": round(hist[-1], 1)},
        "" if rising else "airspeed not increasing",
    )


@check("positive_rate")
def positive_rate(ctx: CheckContext) -> CheckResult:
    """Both VSI AND altimeter increasing — both, not either (TDD §4)."""
    hist = ctx.history[-25:]
    if len(hist) < 10:
        return CheckResult("positive_rate", "UNAVAILABLE", detail="insufficient history")
    t = ctx.tel
    alt_rising = hist[-1].altimeter_ft > hist[0].altimeter_ft + 3.0
    vsi_ok = t.vsi_fpm > 100.0
    obs = {"vsi_fpm": round(t.vsi_fpm, 0),
           "alt_delta_ft": round(hist[-1].altimeter_ft - hist[0].altimeter_ft, 1)}
    ok = vsi_ok and alt_rising
    return CheckResult(
        "positive_rate", "PASS" if ok else "FAIL", obs,
        "" if ok else f"vsi_ok={vsi_ok} alt_rising={alt_rising} (need both)",
    )


@check("safe_to_clean_up")
def safe_to_clean_up(ctx: CheckContext) -> CheckResult:
    min_agl = ctx.extras.get("tolerance", 50.0)
    t = ctx.tel
    pr = positive_rate(ctx)
    ok = t.agl_ft > min_agl and pr.status == "PASS"
    return CheckResult(
        "safe_to_clean_up", "PASS" if ok else "FAIL",
        {"agl_ft": round(t.agl_ft, 0), "positive_rate": pr.status},
        "" if ok else f"agl {t.agl_ft:.0f} (need >{min_agl}) positive_rate={pr.status}",
    )
