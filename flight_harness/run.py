"""CLI entry point.

    python -m flight_harness.run --briefing briefings/kpao_31_c172.yaml \
        --adapter mock --pilot scripted [--attest console] [--transcript out.jsonl]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from .adapters.mock import MockC172Adapter
from .attest import ConsoleAttestor, StubAttestor
from .briefing import load_aircraft_profile, load_briefing
from .checklists import load_checklist
from .harness import Harness
from .sequencer import ScriptedPilot
from .transcript import Transcript

ROOT = Path(__file__).resolve().parent.parent


def build_harness(briefing_path: str, adapter_kind: str = "mock",
                  attest_kind: str = "stub", transcript_path: str | None = None,
                  faults: list | None = None) -> Harness:
    briefing = load_briefing(briefing_path)
    profile = load_aircraft_profile(ROOT / "aircraft" / f"{briefing.aircraft}.yaml")

    if adapter_kind == "mock":
        a = briefing.airport
        adapter = MockC172Adapter(
            runway_heading_mag=a.runway.heading_mag,
            runway_length_ft=a.runway.length_ft,
            field_elev_ft=a.field_elev_ft,
            altimeter_actual_inhg=a.altimeter_inhg,
            wind_dir_mag=a.wind_dir_mag,
            wind_kt=a.wind_kt,
            faults=faults,
        )
    elif adapter_kind == "xplane":
        from .adapters.xplane import XPlaneAdapter
        adapter = XPlaneAdapter(
            runway_heading_true=briefing.airport.runway.heading_mag,
            runway_length_ft=briefing.airport.runway.length_ft,
        )
    else:
        raise SystemExit(f"unknown adapter {adapter_kind!r}")

    attestor = ConsoleAttestor() if attest_kind == "console" else StubAttestor()
    return Harness(adapter, briefing, profile, attestor,
                   Transcript(transcript_path))


def main() -> None:
    p = argparse.ArgumentParser(description="Flight harness takeoff runner")
    p.add_argument("--briefing", default=str(ROOT / "briefings" / "kpao_31_c172.yaml"))
    p.add_argument("--adapter", default="mock", choices=["mock", "xplane"])
    p.add_argument("--pilot", default="scripted", choices=["scripted", "agent"])
    p.add_argument("--attest", default="stub", choices=["stub", "console"])
    p.add_argument("--transcript", default=None)
    p.add_argument("--score", action="store_true", help="print scorecard after run")
    args = p.parse_args()

    harness = build_harness(args.briefing, args.adapter, args.attest, args.transcript)

    if args.pilot == "scripted":
        pilot = ScriptedPilot(
            harness,
            preflight=load_checklist(ROOT / "checklists" / "preflight.yaml"),
            after_takeoff=load_checklist(ROOT / "checklists" / "after_takeoff.yaml"),
        )
        result = harness.run(pilot)
    else:
        from .agent.runner import fly
        result, _ = fly(harness)
    print(f"final phase: {result.final_phase.value}")
    print(f"sim time:    {result.sim_time_s:.1f} s")
    if result.aborted:
        print(f"ABORTED:     {result.abort_code}")
    if args.score:
        from .scoring import score_run
        print(json.dumps(score_run(result, harness), indent=2))


if __name__ == "__main__":
    main()
