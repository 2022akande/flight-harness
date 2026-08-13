"""Transcript: timestamped JSONL event log (TDD §4, §9).

Every tool call, assertion, phase transition, attestation and abort lands here.
This is the audit trail the scorer reads.
"""

from __future__ import annotations

import json
from pathlib import Path


class Transcript:
    def __init__(self, path: str | Path | None = None):
        self.events: list[dict] = []
        self.path = Path(path) if path else None
        self._fh = self.path.open("w", encoding="utf-8") if self.path else None

    def log(self, t: float, kind: str, **data) -> None:
        event = {"t": round(t, 3), "kind": kind, **data}
        self.events.append(event)
        if self._fh:
            self._fh.write(json.dumps(event, default=str) + "\n")
            self._fh.flush()

    def close(self) -> None:
        if self._fh:
            self._fh.close()
            self._fh = None

    def of_kind(self, kind: str) -> list[dict]:
        return [e for e in self.events if e["kind"] == kind]
