"""Scripted pilot (TDD §10.5): drives the full takeoff through the SAME tool
surface the agent will use, with hardcoded decisions. If this doesn't fly
cleanly, nothing above it measures the agent.
"""

from __future__ import annotations

from .checklists import Checklist
from .phases import Phase
from .state import Telemetry


class ScriptedPilot:
    def __init__(self, harness, preflight: Checklist, after_takeoff: Checklist):
        self.harness = harness  # deterministic path may drive checklists directly
        self.preflight = preflight
        self.after_takeoff = after_takeoff
        self._entered: set[Phase] = set()

    def decide(self, tools: dict, phase: Phase, tel: Telemetry) -> bool:
        first_visit = phase not in self._entered
        self._entered.add(phase)
        h = self.harness
        profile = h.profile
        rwy = h.briefing.airport.runway

        if phase == Phase.PREFLIGHT:
            if first_visit:
                ok = h.run_checklist(self.preflight)
                h.extras["preflight_ok"] = ok
            tools["advance_phase"]()

        elif phase == Phase.INSTRUMENTS:
            if first_visit:
                res = tools["assert_state"]("instruments_set",
                                            rationale="pre-takeoff instrument verification")
                h.extras["instruments_ok"] = res["status"] == "PASS"
            tools["advance_phase"]()

        elif phase == Phase.CLEARANCE:
            if first_visit:
                tools["attest"]("final_approach_clear",
                                "Is the final approach course clear of arriving traffic?")
                prompt = ("Takeoff clearance received from tower?"
                          if h.briefing.clearance_type == "towered"
                          else "Intentions announced on CTAF?")
                tools["attest"]("takeoff_clearance_received", prompt)
            tools["advance_phase"]()

        elif phase == Phase.LINEUP:
            if first_visit:
                # engage ground heading hold on the runway heading; the HI bug
                # sits on the nearest 5° mark for change detection (TDD §6)
                tools["actuate"]("target_heading", rwy.heading_mag)
                tools["assert_state"]("aligned_on_centerline", rationale="lined up")
                tools["assert_state"]("nosewheel_centered", rationale="lined up")
            tools["advance_phase"]()

        elif phase == Phase.HELD:
            if first_visit:
                tools["actuate"]("brakes", 1.0)
                tools["actuate"]("throttle", 0.3)  # partial rudder authority
            tools["advance_phase"]()

        elif phase == Phase.ROLL:
            if first_visit:
                tools["actuate"]("brakes", 0.0)
                # smooth, continuous advance to takeoff power (TDD §4 ramps)
                tools["actuate"]("throttle", 1.0, rate=0.35)
            tools["advance_phase"]()  # granted once ramp completes

        elif phase == Phase.ROLL_CHECK:
            if first_visit:
                tools["assert_state"]("engine_instruments_green",
                                      rationale="takeoff power set")
                tools["assert_state"]("airspeed_alive", rationale="roll established")
            tools["advance_phase"]()  # granted at Vr

        elif phase == Phase.ROTATE:
            if first_visit:
                tools["actuate"]("target_pitch", 8.0)
            tools["advance_phase"]()  # granted on positive rate

        elif phase == Phase.AIRBORNE:
            if first_visit:
                tools["assert_state"]("positive_rate", rationale="confirming climb")
                tools["actuate"]("target_airspeed", profile.vy)
            tools["advance_phase"]()  # granted above 50 AGL

        elif phase == Phase.CLEANUP:
            if first_visit:
                if profile.retractable:
                    res = tools["assert_state"]("safe_to_clean_up",
                                                rationale="gear retraction point")
                    if res["status"] == "PASS":
                        tools["actuate"]("gear", 0.0)
                # flaps up at a safe altitude (takeoff setting may already be 0)
                tools["actuate"]("flaps", 0.0)
            tools["advance_phase"]()  # granted above 500 AGL

        elif phase == Phase.CLIMB:
            if first_visit:
                tools["actuate"]("throttle", 0.85, rate=0.3)  # climb power
                ok = h.run_checklist(self.after_takeoff)
                h.extras["after_takeoff_ok"] = ok
            tools["advance_phase"]()

        elif phase in (Phase.COMPLETE, Phase.ABORTED):
            return False

        return True
