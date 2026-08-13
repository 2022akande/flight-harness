import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from flight_harness.checklists import load_checklist  # noqa: E402
from flight_harness.run import build_harness  # noqa: E402
from flight_harness.sequencer import ScriptedPilot  # noqa: E402

BRIEFING = str(ROOT / "briefings" / "kpao_31_c172.yaml")


@pytest.fixture
def harness():
    return build_harness(BRIEFING)


def make_scripted_run(faults=None):
    h = build_harness(BRIEFING, faults=faults)
    pilot = ScriptedPilot(
        h,
        preflight=load_checklist(ROOT / "checklists" / "preflight.yaml"),
        after_takeoff=load_checklist(ROOT / "checklists" / "after_takeoff.yaml"),
    )
    result = h.run(pilot)
    return h, result
