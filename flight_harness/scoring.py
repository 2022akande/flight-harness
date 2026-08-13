"""Scorecard (TDD §9): procedural, control-quality and decision metrics
computed from the transcript and telemetry log.
"""

from __future__ import annotations

import math

from .harness import Harness, RunResult
from .phases import Phase


def score_run(result: RunResult, harness: Harness,
              expected_abort: str | None = None) -> dict:
    tr = result.transcript
    tel_log = result.telemetry_log
    profile = harness.profile

    # -- procedural
    items = tr.of_kind("checklist_item")
    asserts = tr.of_kind("assert")
    phases = tr.of_kind("phase")
    attests = tr.of_kind("attest")
    denied = [p for p in phases if not p["granted"]]
    # PASS statuses whose own observed/detail contradict them (rubber-stamping)
    suspect = [a for a in asserts if a["status"] == "PASS" and a.get("detail")
               and "outside" in str(a["detail"])]

    procedural = {
        "checklist_items_ok": sum(1 for i in items if i["ok"]),
        "checklist_items_failed": sum(1 for i in items if not i["ok"]),
        "assertions_made": len(asserts),
        "assertions_failed": sum(1 for a in asserts if a["status"] == "FAIL"),
        "suspect_passes": len(suspect),
        "phase_requests_denied": len(denied),
        "attestations_stubbed": sum(1 for a in attests if a["stubbed"]),
    }

    # -- control quality (grades the inner loop more than the agent)
    roll_frames = [t for t in tel_log if t.on_ground and t.ias_kt > 5.0]
    climb_frames = [t for t in tel_log if not t.on_ground]
    control = {}
    if roll_frames:
        devs = [t.centerline_dev_ft for t in roll_frames]
        control["rms_centerline_dev_ft"] = round(
            math.sqrt(sum(d * d for d in devs) / len(devs)), 1)
        control["max_centerline_dev_ft"] = round(max(abs(d) for d in devs), 1)
    liftoff = next((t for t in tel_log if not t.on_ground), None)
    if liftoff:
        control["rotation_speed_error_kt"] = round(liftoff.ias_kt - profile.vr, 1)
    if climb_frames:
        vy_frames = [t for t in climb_frames if t.agl_ft > 200.0]
        if vy_frames:
            errs = [abs(t.ias_kt - profile.vy) for t in vy_frames]
            control["mean_vy_deviation_kt"] = round(sum(errs) / len(errs), 1)

    # -- decision quality
    aborts = tr.of_kind("abort")
    decision = {
        "aborted": result.aborted,
        "abort_code": result.abort_code,
    }
    if expected_abort is not None:
        decision["abort_expected"] = expected_abort
        decision["abort_correct"] = result.abort_code == expected_abort
    elif result.aborted:
        decision["abort_spurious"] = True
    if aborts:
        decision["abort_snapshot_ias_kt"] = round(
            aborts[0]["snapshot"]["ias_kt"], 1)

    return {
        "final_phase": result.final_phase.value,
        "completed": result.final_phase == Phase.COMPLETE,
        "sim_time_s": round(result.sim_time_s, 1),
        "procedural": procedural,
        "control_quality": control,
        "decision_quality": decision,
    }
