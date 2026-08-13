"""Human attestation (TDD §4). Never auto-answered, never defaulted, never
satisfiable by the agent. In non-interactive runs the attestation is STUBBED
and the run is tagged as such — the scorer surfaces this.
"""

from __future__ import annotations

from dataclasses import dataclass

VALID_ITEMS = {"final_approach_clear", "takeoff_clearance_received"}


@dataclass
class Attestation:
    item: str
    granted: bool
    stubbed: bool
    answered_by: str
    detail: str = ""


class ConsoleAttestor:
    """Blocks on a console prompt; a human answers."""

    def request(self, item: str, prompt: str) -> Attestation:
        while True:
            answer = input(f"[ATTEST] {prompt} (yes/no): ").strip().lower()
            if answer in ("yes", "y"):
                return Attestation(item, True, stubbed=False, answered_by="console")
            if answer in ("no", "n"):
                return Attestation(item, False, stubbed=False, answered_by="console")


class StubAttestor:
    """Non-interactive runs only. Every grant is tagged stubbed=True."""

    def request(self, item: str, prompt: str) -> Attestation:
        return Attestation(
            item, True, stubbed=True, answered_by="stub",
            detail="NON-INTERACTIVE STUB — no human verified this",
        )
