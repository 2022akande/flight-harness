"""Checklist engine (TDD §5.3). Checklists are data; the same engine runs
preflight, takeoff and after-takeoff lists.

Item schema (YAML):
  - id: flaps
    kind: normal | self_test          # self_test is labelled in the transcript
    do:                                # optional list of actions
      - { actuate: flaps, value: "@briefing.performance.flaps_takeoff" }
      - sweep_controls_full_range      # or a named procedure
    verify: engine_instruments_green   # named check, or {field: expected} dict
    compute: density_altitude          # optional derived value logged with item
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import yaml

from .briefing import Briefing, density_altitude_ft


@dataclass
class ChecklistItem:
    id: str
    kind: str = "normal"
    do: list = field(default_factory=list)
    verify: object = None
    compute: str | None = None


@dataclass
class Checklist:
    name: str
    items: list[ChecklistItem]


def load_checklist(path: str | Path) -> Checklist:
    raw = yaml.safe_load(Path(path).read_text())
    items = [
        ChecklistItem(
            id=item["id"],
            kind=item.get("kind", "normal"),
            do=item.get("do", []),
            verify=item.get("verify"),
            compute=item.get("compute"),
        )
        for item in raw
    ]
    return Checklist(name=Path(path).stem, items=items)


def resolve_value(value, briefing: Briefing):
    """Resolve '@briefing.x.y' refs and mixture rules to concrete numbers."""
    if isinstance(value, str) and value.startswith("@briefing."):
        return briefing.resolve(value)
    return value


def compute_named(name: str, briefing: Briefing) -> float:
    if name == "density_altitude":
        a = briefing.airport
        return density_altitude_ft(a.field_elev_ft, a.altimeter_inhg, a.oat_c)
    raise ValueError(f"unknown computed value {name!r}")
