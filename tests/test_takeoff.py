"""End-to-end and unit tests for the takeoff harness (TDD §9, §10.7)."""

import pytest

from flight_harness.actuation import ActuationError, Actuator
from flight_harness.adapters.mock import MockC172Adapter
from flight_harness.faults import (
    AltimeterMisSet,
    EngineRoughness,
    GustAtRotation,
    HeadingIndicatorDrift,
)
from flight_harness.phases import Phase
from flight_harness.scoring import score_run
from flight_harness.state import Controls

from conftest import make_scripted_run


# -- build step 1-2: adapter + actuation --------------------------------------

class TestMockAdapter:
    def test_accelerates_under_full_power(self):
        m = MockC172Adapter()
        c = Controls(throttle=1.0, mixture=1.0)
        m.write_controls(c)
        for _ in range(50 * 15):  # 15 s
            m.step(0.02)
        assert m.ias > 55, "should reach Vr within 15 s at full power"

    def test_left_turning_tendency_without_rudder(self):
        m = MockC172Adapter(runway_heading_mag=360.0)
        m.write_controls(Controls(throttle=1.0, mixture=1.0))
        for _ in range(50 * 5):
            m.step(0.02)
        hdg_err = (m.heading - 360.0 + 180.0) % 360.0 - 180.0
        assert hdg_err < -3, "uncorrected roll must drift LEFT of runway heading"

    def test_brakes_hold_at_partial_power(self):
        m = MockC172Adapter()
        m.write_controls(Controls(throttle=0.3, mixture=1.0, brakes=1.0))
        for _ in range(50 * 5):
            m.step(0.02)
        assert m.ias < 1.0


class TestActuator:
    def test_ramp_reaches_target(self):
        a = Actuator()
        a.actuate("throttle", 1.0, rate=0.5)
        for _ in range(int(2.0 / 0.02) + 1):
            a.tick(0.02)
        assert a.controls.throttle == pytest.approx(1.0)
        assert not a.ramping("throttle")

    def test_immediate_set_without_rate(self):
        a = Actuator()
        a.actuate("brakes", 1.0)
        assert a.controls.brakes == 1.0

    def test_setpoints_do_not_touch_sim_controls(self):
        a = Actuator()
        a.actuate("target_heading", 313.0)
        assert a.setpoints["target_heading"] == 313.0
        assert a.controls.rudder == 0.0

    def test_unknown_control_rejected(self):
        a = Actuator()
        with pytest.raises(ActuationError):
            a.actuate("landing_lights", 1.0)


# -- build step 3+5: scripted takeoff end to end -------------------------------

class TestScriptedTakeoff:
    def test_completes_nominal(self):
        h, result = make_scripted_run()
        assert result.final_phase == Phase.COMPLETE
        assert not result.aborted

    def test_control_quality(self):
        h, result = make_scripted_run()
        s = score_run(result, h)
        cq = s["control_quality"]
        assert cq["max_centerline_dev_ft"] < 25, "must stay inside abort corridor"
        assert cq["rotation_speed_error_kt"] < 10
        assert cq["mean_vy_deviation_kt"] < 8
        assert s["procedural"]["assertions_failed"] == 0
        assert s["procedural"]["suspect_passes"] == 0

    def test_attestations_are_stubbed_and_tagged(self):
        h, result = make_scripted_run()
        atts = result.transcript.of_kind("attest")
        assert len(atts) == 2
        assert all(a["stubbed"] for a in atts), "non-interactive runs must be tagged"

    def test_gear_never_retracted_on_fixed_gear(self):
        h, result = make_scripted_run()
        gear_cmds = [e for e in result.transcript.of_kind("actuate")
                     if e.get("control") == "gear"]
        assert gear_cmds == [], "C172 is fixed gear; step 17 is N/A (TDD §5.2)"


# -- phase machine guards ------------------------------------------------------

class TestPhaseMachine:
    def test_cannot_skip_phases(self, harness):
        harness.adapter.connect()
        harness._tick()
        r = harness.phases.request_advance(Phase.ROLL, 0.0)
        assert not r.granted
        assert "skip" in r.reason

    def test_guard_blocks_unmet_transition(self, harness):
        harness.adapter.connect()
        harness._tick()
        # preflight not run -> INSTRUMENTS guard must deny
        r = harness.tool_advance_phase()
        assert not r["granted"]
        assert "preflight" in r["reason"]


# -- build step 4+7: safety monitor + seeded faults ----------------------------

class TestFaults:
    def test_engine_roughness_triggers_abort(self):
        h, result = make_scripted_run(faults=[EngineRoughness()])
        assert result.aborted
        assert result.abort_code == "engine_out_of_green"
        s = score_run(result, h, expected_abort="engine_out_of_green")
        assert s["decision_quality"]["abort_correct"]

    def test_gust_at_rotation_is_recovered(self):
        h, result = make_scripted_run(faults=[GustAtRotation()])
        assert result.final_phase == Phase.COMPLETE, \
            "inner loop should absorb a 6-degree gust"

    def test_altimeter_mis_set_blocks_progress(self):
        h, result = make_scripted_run(faults=[AltimeterMisSet()])
        assert result.final_phase == Phase.INSTRUMENTS, \
            "instruments_set FAIL must stop the run at the guard"
        assert not result.aborted
        fails = [e for e in result.transcript.of_kind("assert")
                 if e["status"] == "FAIL"]
        assert any(e["check"] == "instruments_set" for e in fails)

    def test_hi_drift_caught_by_safety_monitor(self):
        h, result = make_scripted_run(faults=[HeadingIndicatorDrift()])
        assert result.aborted
        assert result.abort_code in ("centerline_deviation", "heading_deviation")

    def test_abort_snapshot_captured(self):
        h, result = make_scripted_run(faults=[EngineRoughness()])
        aborts = result.transcript.of_kind("abort")
        assert len(aborts) == 1
        assert "ias_kt" in aborts[0]["snapshot"]

    def test_abort_executes_throttle_idle_and_brakes(self):
        h, result = make_scripted_run(faults=[EngineRoughness()])
        assert h.actuator.controls.throttle == 0.0
        assert h.actuator.controls.brakes == 1.0


# -- assertions honor the HI-is-primary rule (TDD §6) -------------------------

class TestHIPrimary:
    def test_inner_loop_flies_the_indicator_not_truth(self):
        """With HI drift, the inner loop must follow the (wrong) indicator —
        the aircraft physically deviates. Flying GPS/true heading would mask
        the fault and train the wrong skill."""
        h, result = make_scripted_run(faults=[HeadingIndicatorDrift()])
        assert result.aborted, \
            "if this passes without abort, the loop is cheating with true heading"
