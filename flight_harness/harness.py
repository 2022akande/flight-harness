"""The harness: owns the tick loop and exposes the tool surface (TDD §4).

Tick structure (50 Hz):
    adapter.step -> read telemetry -> inner_loop.tick -> actuator.tick
    -> safety.check (may preempt) -> write controls

The pilot (scripted sequencer or agent) is called back at ~2 Hz with the tool
surface. It is never in the 50 Hz path.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

from .actuation import ActuationError, Actuator
from .adapters.base import SimAdapter
from .assertions import CheckContext, run_check
from .attest import VALID_ITEMS, Attestation, StubAttestor
from .briefing import AircraftProfile, Briefing
from .checklists import Checklist, compute_named, resolve_value
from .inner_loop import InnerLoop
from .phases import Phase, PhaseMachine, TransitionResult
from .safety import SafetyMonitor
from .state import Telemetry
from .transcript import Transcript

TICK_DT = 0.02  # 50 Hz
PILOT_EVERY_TICKS = 25  # pilot decides at 2 Hz


@dataclass
class RunResult:
    final_phase: Phase
    aborted: bool
    abort_code: str | None
    sim_time_s: float
    transcript: Transcript
    telemetry_log: list[Telemetry]


class Harness:
    def __init__(
        self,
        adapter: SimAdapter,
        briefing: Briefing,
        profile: AircraftProfile,
        attestor=None,
        transcript: Transcript | None = None,
    ):
        self.adapter = adapter
        self.briefing = briefing
        self.profile = profile
        self.attestor = attestor or StubAttestor()
        self.transcript = transcript or Transcript()
        self.actuator = Actuator()
        self.inner_loop = InnerLoop(self.actuator)
        self.safety = SafetyMonitor(briefing, profile)
        self.phases = PhaseMachine()
        self.tel = Telemetry()
        self.history: deque[Telemetry] = deque(maxlen=100)  # ~2 s at 50 Hz
        self.telemetry_log: list[Telemetry] = []
        self.abort_reason = None
        self.extras: dict = {}  # e.g. control sweep results for the self-test check
        self._register_guards()

    # -- tool surface (what the pilot/agent sees) -----------------------------

    def tool_actuate(self, control: str, value: float, rate: float | None = None) -> dict:
        try:
            result = self.actuator.actuate(control, value, rate)
        except ActuationError as e:
            result = {"error": str(e)}
        self.transcript.log(self.tel.t, "actuate", **result)
        return result

    def tool_read(self, fields: list[str] | None = None) -> dict:
        snap = self.tel.to_dict()
        snap["phase"] = self.phases.phase.value
        if fields:
            snap = {k: snap[k] for k in fields if k in snap} | {"t": snap["t"]}
        return snap

    def tool_assert_state(self, check: str, rationale: str = "",
                          tolerance: float | None = None) -> dict:
        ctx = CheckContext(
            tel=self.tel, history=list(self.history),
            briefing=self.briefing, profile=self.profile, extras=dict(self.extras),
        )
        result = run_check(check, ctx, tolerance)
        self.transcript.log(
            self.tel.t, "assert", check=check, status=result.status,
            observed=result.observed, detail=result.detail, rationale=rationale,
        )
        return {"check": check, "status": result.status,
                "observed": result.observed, "detail": result.detail}

    def tool_attest(self, item: str, prompt: str) -> dict:
        if item not in VALID_ITEMS:
            return {"error": f"unknown attestation item {item!r}"}
        att: Attestation = self.attestor.request(item, prompt)
        self.transcript.log(
            self.tel.t, "attest", item=item, granted=att.granted,
            stubbed=att.stubbed, answered_by=att.answered_by, detail=att.detail,
        )
        self.extras.setdefault("attestations", {})[item] = att
        return {"item": item, "granted": att.granted, "stubbed": att.stubbed}

    def tool_advance_phase(self) -> dict:
        target = self.phases.next_phase()
        if target is None:
            return {"granted": False, "phase": self.phases.phase.value,
                    "reason": "no further phases"}
        result: TransitionResult = self.phases.request_advance(target, self.tel.t)
        self.transcript.log(
            self.tel.t, "phase",
            requested=target.value, granted=result.granted,
            phase=result.phase.value, reason=result.reason,
        )
        return {"granted": result.granted, "phase": result.phase.value,
                "reason": result.reason}

    def tool_request_abort(self, reason: str) -> dict:
        self._execute_abort("pilot_requested", reason)
        return {"aborted": True, "reason": reason}

    def tools(self) -> dict:
        return {
            "actuate": self.tool_actuate,
            "read": self.tool_read,
            "assert_state": self.tool_assert_state,
            "attest": self.tool_attest,
            "advance_phase": self.tool_advance_phase,
            "request_abort": self.tool_request_abort,
        }

    # -- procedures (invoked from checklists) ---------------------------------

    def sweep_controls_full_range(self) -> dict:
        """Harness self-test: command each surface through its range and confirm
        the observed deflection follows. Proves our pipeline isn't stuck; NOT an
        airworthiness check (TDD §3.2)."""
        results = {}
        for surface, tel_field in (
            ("aileron", "aileron_deflect"),
            ("elevator", "elevator_deflect"),
            ("rudder", "rudder_deflect"),
        ):
            ok = True
            for target in (1.0, -1.0, 0.0):
                setattr(self.actuator.controls, surface, target)
                self._tick()
                if abs(getattr(self.tel, tel_field) - target) > 0.2:
                    ok = False
            results[surface] = ok
        self.extras["control_sweep"] = results
        self.transcript.log(self.tel.t, "self_test", name="control_sweep", results=results)
        return results

    def run_checklist(self, checklist: Checklist) -> bool:
        """Execute a checklist deterministically. Returns True if all verified.
        (The agent path instead drives items itself via the tool surface.)"""
        all_ok = True
        for item in checklist.items:
            computed = None
            if item.compute:
                computed = compute_named(item.compute, self.briefing)
            for action in item.do:
                if isinstance(action, str):
                    getattr(self, action)()  # named procedure
                elif isinstance(action, dict) and "actuate" in action:
                    value = resolve_value(action["value"], self.briefing)
                    if value == "rich_if_da_below_3000":
                        da = computed if computed is not None else compute_named(
                            "density_altitude", self.briefing)
                        value = 1.0 if da < self.profile.full_rich_below_density_alt_ft else 0.8
                    self.tool_actuate(action["actuate"], float(value),
                                      action.get("rate"))
            # let actuations settle before verifying
            for _ in range(10):
                self._tick()
            ok = True
            if isinstance(item.verify, str):
                res = self.tool_assert_state(item.verify, rationale=f"checklist:{item.id}")
                ok = res["status"] == "PASS"
            elif isinstance(item.verify, dict):
                for field_name, expected in item.verify.items():
                    expected = float(resolve_value(expected, self.briefing))
                    actual = getattr(self.tel, field_name)
                    if abs(actual - expected) > 0.05:
                        ok = False
            self.transcript.log(
                self.tel.t, "checklist_item", checklist=checklist.name,
                item=item.id, item_kind=item.kind, ok=ok, computed=computed,
            )
            all_ok = all_ok and ok
        return all_ok

    # -- tick loop ------------------------------------------------------------

    def _tick(self) -> None:
        self.adapter.step(TICK_DT)
        self.tel = self.adapter.read()
        self.history.append(self.tel)
        self.telemetry_log.append(self.tel)
        self.inner_loop.tick(self.tel, TICK_DT)
        self.actuator.tick(TICK_DT)
        if self.abort_reason is None:
            reason = self.safety.check(
                self.tel, self.phases.phase.value, self.actuator.controls.throttle
            )
            if reason is not None:
                self._execute_abort(reason.code, reason.detail, reason.snapshot)
        self.adapter.write_controls(self.actuator.controls)

    def _execute_abort(self, code: str, detail: str, snapshot: dict | None = None) -> None:
        # deterministic, immediate: throttle idle, brakes, kill setpoints
        self.abort_reason = code
        self.actuator.actuate("throttle", 0.0)
        self.actuator.actuate("brakes", 1.0)
        self.actuator.clear_setpoint("target_pitch")
        self.actuator.clear_setpoint("target_airspeed")
        self.phases.abort(self.tel.t, f"{code}: {detail}")
        self.transcript.log(
            self.tel.t, "abort", code=code, detail=detail,
            snapshot=snapshot or self.tel.to_dict(),
        )

    def run(self, pilot, max_sim_time_s: float = 300.0) -> RunResult:
        """Main loop. `pilot.decide(tools, phase, telemetry)` is called at 2 Hz;
        it returns False to finish."""
        self.adapter.connect()
        try:
            self._tick()  # prime telemetry
            ticks = 0
            while self.tel.t < max_sim_time_s:
                if self.phases.phase in (Phase.COMPLETE, Phase.ABORTED):
                    # a few settle ticks so the log captures the end state
                    for _ in range(25):
                        self._tick()
                    break
                if ticks % PILOT_EVERY_TICKS == 0:
                    keep_going = pilot.decide(
                        self.tools(), self.phases.phase, self.tel.copy()
                    )
                    if keep_going is False:
                        break
                self._tick()
                ticks += 1
        finally:
            self.adapter.close()
            self.transcript.close()
        return RunResult(
            final_phase=self.phases.phase,
            aborted=self.phases.phase == Phase.ABORTED,
            abort_code=self.abort_reason,
            sim_time_s=self.tel.t,
            transcript=self.transcript,
            telemetry_log=self.telemetry_log,
        )

    # -- phase guards (TDD §6) ------------------------------------------------

    def _register_guards(self) -> None:
        g = self.phases.guards
        checklist_ok = self.extras  # closure over extras/checklist state

        def guard_instruments():
            ok = self.extras.get("preflight_ok")
            return (bool(ok), "preflight checklist not all PASS" if not ok else "")

        def guard_clearance():
            ok = self.extras.get("instruments_ok")
            return (bool(ok), "instrument checks not PASS" if not ok else "")

        def guard_lineup():
            atts = self.extras.get("attestations", {})
            missing = [i for i in VALID_ITEMS if i not in atts or not atts[i].granted]
            return (not missing, f"missing attestations: {missing}" if missing else "")

        def guard_held():
            ctx = CheckContext(self.tel, list(self.history), self.briefing,
                               self.profile, dict(self.extras))
            res = run_check("aligned_on_centerline", ctx)
            return (res.status == "PASS", res.detail)

        def guard_roll():
            c = self.actuator.controls
            ok = c.brakes > 0.9 and 0.15 <= c.throttle <= 0.5
            return (ok, f"need brakes held and partial power; brakes={c.brakes:.1f} "
                        f"throttle={c.throttle:.2f}" if not ok else "")

        def guard_roll_check():
            ok = self.actuator.controls.throttle >= 0.99 and not self.actuator.ramping("throttle")
            return (ok, "throttle not yet at takeoff power" if not ok else "")

        def guard_rotate():
            ok = self.tel.ias_kt >= self.profile.vr
            return (ok, f"ias {self.tel.ias_kt:.0f} < Vr {self.profile.vr}" if not ok else "")

        def guard_airborne():
            ctx = CheckContext(self.tel, list(self.history), self.briefing,
                               self.profile, dict(self.extras))
            res = run_check("positive_rate", ctx)
            return (res.status == "PASS", res.detail)

        def guard_cleanup():
            ok = self.tel.agl_ft > 50.0
            return (ok, f"agl {self.tel.agl_ft:.0f} ft too low to clean up" if not ok else "")

        def guard_climb():
            ok = self.tel.agl_ft > 500.0
            return (ok, f"agl {self.tel.agl_ft:.0f} ft, need 500 for climb power" if not ok else "")

        def guard_complete():
            ok = self.extras.get("after_takeoff_ok")
            return (bool(ok), "after-takeoff checklist not done" if not ok else "")

        g[Phase.INSTRUMENTS] = guard_instruments
        g[Phase.CLEARANCE] = guard_clearance
        g[Phase.LINEUP] = guard_lineup
        g[Phase.HELD] = guard_held
        g[Phase.ROLL] = guard_roll
        g[Phase.ROLL_CHECK] = guard_roll_check
        g[Phase.ROTATE] = guard_rotate
        g[Phase.AIRBORNE] = guard_airborne
        g[Phase.CLEANUP] = guard_cleanup
        g[Phase.CLIMB] = guard_climb
        g[Phase.COMPLETE] = guard_complete
        assert checklist_ok is self.extras
