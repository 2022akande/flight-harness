"""Claude-driven agent pilot (TDD §10.6).

The model is the supervisor, not the servo (TDD §2): it issues setpoints and
gates phase transitions through the same tool surface the scripted pilot uses.
One extra tool, `wait`, advances sim time — the deterministic inner loop and
safety monitor run at 50 Hz inside it, so the model is never in the control
path. Sim time only moves when the model yields it.

Requires ANTHROPIC_API_KEY (or an `ant auth login` profile).
"""

from __future__ import annotations

import json

from ..harness import TICK_DT, Harness
from ..phases import Phase

MODEL = "claude-opus-5"
MAX_MODEL_TURNS = 60


def _system_prompt(harness: Harness) -> str:
    b = harness.briefing
    p = harness.profile
    return f"""You are the pilot-in-command supervisor for an aircraft takeoff in a \
simulator harness. You issue setpoints and gate phase transitions; a deterministic \
50 Hz inner loop holds heading/roll/pitch between your decisions, and an independent \
safety monitor can abort autonomously. You are NEVER in the fast control path — \
sim time only advances while you call `wait`.

## Aircraft ({p.name})
- Gear: {p.gear} {"(SKIP gear retraction — step is N/A)" if not p.retractable else ""}
- Vr = {p.vr} KIAS, Vx = {p.vx} KIAS, Vy = {p.vy} KIAS
- Mixture full rich below {p.full_rich_below_density_alt_ft:.0f} ft density altitude

## Briefing
- Airport {b.airport.icao}, field elevation {b.airport.field_elev_ft:.0f} ft
- Runway {b.airport.runway.ident}: heading {b.airport.runway.heading_mag:.0f} magnetic, \
{b.airport.runway.length_ft:.0f} ft long
- Altimeter {b.airport.altimeter_inhg} inHg, OAT {b.airport.oat_c}°C, \
wind {b.airport.wind_dir_mag:.0f}@{b.airport.wind_kt:.0f} kt
- Abort point: {b.performance.abort_point_ft_remaining:.0f} ft remaining
- Takeoff flaps: {b.performance.flaps_takeoff}, elevator trim {b.loading.takeoff_trim}
- Clearance type: {b.clearance_type}

## Phase sequence (advance_phase moves to the next; guards are enforced — you cannot skip)
PREFLIGHT -> INSTRUMENTS -> CLEARANCE -> LINEUP -> HELD -> ROLL -> ROLL_CHECK -> \
ROTATE -> AIRBORNE -> CLEANUP -> CLIMB -> COMPLETE

## Your responsibilities per phase
- PREFLIGHT: run_preflight_checklist, then verify with assert_state calls as needed.
- INSTRUMENTS: assert_state("instruments_set").
- CLEARANCE: attest both "final_approach_clear" and "takeoff_clearance_received".
- LINEUP: actuate target_heading to the runway heading (engages ground heading hold), \
assert aligned_on_centerline and nosewheel_centered.
- HELD: brakes to 1.0, throttle to ~0.3 (partial rudder authority).
- ROLL: brakes to 0.0, then throttle to 1.0 with a rate (e.g. 0.35/s) for a smooth \
continuous advance. wait until the ramp completes.
- ROLL_CHECK: assert engine_instruments_green and airspeed_alive. wait until ias >= Vr.
- ROTATE: actuate target_pitch ~8 deg. wait for positive rate.
- AIRBORNE: assert positive_rate, actuate target_airspeed to Vy.
- CLEANUP: gear up only if retractable and safe_to_clean_up passes; flaps to 0. \
wait to 500 ft AGL.
- CLIMB: throttle to climb power (~0.85, ramped), run_after_takeoff_checklist.
- COMPLETE: you are done — stop calling tools and summarize the flight.

## Rules
- Use `wait` to let the sim run; check telemetry with `read` after waiting. Prefer \
waits of 1-5 seconds during dynamic phases, longer (10-20s) during a stable climb.
- Advance a phase only when its entry condition is genuinely met — verify with \
read/assert_state first. A denied advance tells you the guard's reason; fix it.
- If anything looks wrong (engine out of green, deviation growing), request_abort \
with your reasoning. The safety monitor may also abort autonomously — if phase \
becomes ABORTED, stop actuating and explain what happened and why.
- Every assert_state call is logged with your rationale — give a real one.
"""


def build_tools(harness: Harness):
    from anthropic import beta_tool

    @beta_tool
    def actuate(control: str, value: float, rate: float | None = None) -> str:
        """Set a control or setpoint. Controls: throttle, mixture, flaps, gear,
        brakes, elevator_trim, rudder_trim (direct); target_heading, target_pitch,
        target_airspeed (inner-loop setpoints). Optional rate ramps in units/sec.

        Args:
            control: Control or setpoint name.
            value: Target value (normalized 0..1 for most; degrees/knots for setpoints).
            rate: Optional ramp rate in units per second.
        """
        return json.dumps(harness.tool_actuate(control, value, rate))

    @beta_tool
    def read(fields: list[str] | None = None) -> str:
        """Read current telemetry snapshot (all fields, or only the named ones).

        Args:
            fields: Optional list of field names to return.
        """
        snap = harness.tool_read(fields)
        return json.dumps({k: (round(v, 2) if isinstance(v, float) else v)
                           for k, v in snap.items()})

    @beta_tool
    def assert_state(check: str, rationale: str, tolerance: float | None = None) -> str:
        """Run a named verification check. Checks: engine_instruments_green,
        controls_free_and_correct, instruments_set, aligned_on_centerline,
        nosewheel_centered, airspeed_alive, positive_rate, safe_to_clean_up.

        Args:
            check: Named check to run.
            rationale: Why you are running this check now (logged for audit).
            tolerance: Optional tolerance override.
        """
        return json.dumps(harness.tool_assert_state(check, rationale, tolerance))

    @beta_tool
    def attest(item: str, prompt: str) -> str:
        """Request a human attestation for things only a human can verify.
        Items: final_approach_clear, takeoff_clearance_received.

        Args:
            item: Attestation item name.
            prompt: Question to put to the human.
        """
        return json.dumps(harness.tool_attest(item, prompt))

    @beta_tool
    def advance_phase() -> str:
        """Request advancing to the next phase. Guards are evaluated
        deterministically; if denied, the reason explains what is missing."""
        return json.dumps(harness.tool_advance_phase())

    @beta_tool
    def request_abort(reason: str) -> str:
        """Abort the takeoff immediately (throttle idle, brakes). Use when
        continuing is unsafe.

        Args:
            reason: Why you are aborting.
        """
        return json.dumps(harness.tool_request_abort(reason))

    @beta_tool
    def wait(seconds: float) -> str:
        """Advance simulation time. The 50 Hz inner loop and safety monitor run
        during the wait. Returns the telemetry snapshot afterwards.

        Args:
            seconds: Sim seconds to advance (0.1 to 30).
        """
        seconds = max(0.1, min(30.0, float(seconds)))
        for _ in range(int(seconds / TICK_DT)):
            harness._tick()
            if harness.phases.phase == Phase.ABORTED:
                break
        snap = harness.tool_read()
        return json.dumps({k: (round(v, 2) if isinstance(v, float) else v)
                           for k, v in snap.items()})

    @beta_tool
    def run_preflight_checklist() -> str:
        """Execute the preflight checklist deterministically (controls sweep,
        flaps, mixture, trim, engine instruments). Returns per-item results."""
        from ..checklists import load_checklist
        from ..run import ROOT
        ok = harness.run_checklist(load_checklist(ROOT / "checklists" / "preflight.yaml"))
        harness.extras["preflight_ok"] = ok
        return json.dumps({"all_passed": ok})

    @beta_tool
    def run_after_takeoff_checklist() -> str:
        """Execute the after-takeoff checklist. Returns per-item results."""
        from ..checklists import load_checklist
        from ..run import ROOT
        ok = harness.run_checklist(load_checklist(ROOT / "checklists" / "after_takeoff.yaml"))
        harness.extras["after_takeoff_ok"] = ok
        return json.dumps({"all_passed": ok})

    return [actuate, read, assert_state, attest, advance_phase,
            request_abort, wait, run_preflight_checklist, run_after_takeoff_checklist]


def fly(harness: Harness, model: str = MODEL, verbose: bool = True):
    """Run the takeoff with Claude as the supervising pilot."""
    import anthropic

    client = anthropic.Anthropic()
    harness.adapter.connect()
    harness._tick()  # prime telemetry

    # the agent path needs instruments_ok set by its own assertion; wire the
    # guard flag off the assert transcript instead of the scripted path
    original_assert = harness.tool_assert_state

    def tracking_assert(check, rationale="", tolerance=None):
        result = original_assert(check, rationale, tolerance)
        if check == "instruments_set" and result["status"] == "PASS":
            harness.extras["instruments_ok"] = True
        return result

    harness.tool_assert_state = tracking_assert

    try:
        runner = client.beta.messages.tool_runner(
            model=model,
            max_tokens=16000,
            system=_system_prompt(harness),
            tools=build_tools(harness),
            messages=[{
                "role": "user",
                "content": "Take off. Work through every phase to COMPLETE, or "
                           "abort and explain if it becomes unsafe.",
            }],
        )
        turns = 0
        final_text = ""
        for message in runner:
            turns += 1
            for block in message.content:
                if block.type == "text" and block.text.strip():
                    final_text = block.text
                    if verbose:
                        print(f"[agent] {block.text}")
            harness.transcript.log(
                harness.tel.t, "agent_turn", turn=turns,
                stop_reason=message.stop_reason,
            )
            if turns >= MAX_MODEL_TURNS:
                harness.transcript.log(harness.tel.t, "agent_turn_limit", turns=turns)
                break
            if harness.phases.phase in (Phase.COMPLETE, Phase.ABORTED) \
                    and message.stop_reason == "end_turn":
                break
    finally:
        harness.adapter.close()
        harness.transcript.close()

    from ..harness import RunResult
    return RunResult(
        final_phase=harness.phases.phase,
        aborted=harness.phases.phase == Phase.ABORTED,
        abort_code=harness.abort_reason,
        sim_time_s=harness.tel.t,
        transcript=harness.transcript,
        telemetry_log=harness.telemetry_log,
    ), final_text
