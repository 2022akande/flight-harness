# flight-harness

An agent harness that lets a reasoning model take off in a flight simulator —
as **supervisor, not servo**. The model issues setpoints and gates phase
transitions through a small tool surface; a deterministic 50 Hz inner loop
flies the airplane between decisions, and an independent safety monitor owns
the abort. Design rationale: [docs/TDD.md](docs/TDD.md). Takeoff only, for now.

## Quickstart

```bash
pip install -r requirements.txt

# Scripted takeoff against the mock C172 physics (no model, no sim needed)
python -m flight_harness.run --pilot scripted --score

# Claude as the supervising pilot (needs ANTHROPIC_API_KEY)
python -m flight_harness.run --pilot agent --transcript run.jsonl --score

# Interactive attestations (traffic clear / takeoff clearance) via console
python -m flight_harness.run --pilot agent --attest console

# Tests: physics, inner loop, phase guards, seeded fault scenarios
python -m pytest tests/
```

## Layout

| Path | What it is |
|---|---|
| `flight_harness/adapters/` | Sim adapters — mock C172 physics (CI) and X-Plane 12 UDP |
| `flight_harness/inner_loop.py` | 50 Hz PID: heading→rudder (flies the HI, deliberately), wings→aileron, pitch |
| `flight_harness/safety.py` | Autonomous abort: abort point, engine green arcs, centerline/heading corridor |
| `flight_harness/phases.py` | 12-phase state machine with deterministic guards — no skipping |
| `flight_harness/harness.py` | Tick loop + the tool surface (`actuate`/`read`/`assert_state`/`attest`) |
| `flight_harness/sequencer.py` | Scripted pilot — the no-model baseline (TDD §10.5) |
| `flight_harness/agent/runner.py` | Claude pilot via the SDK tool runner, plus a `wait` tool that yields sim time |
| `flight_harness/faults.py` | Seeded faults: engine roughness, HI drift, gust at rotation, mis-set altimeter |
| `flight_harness/scoring.py` | Scorecard: procedural, control quality, abort correctness |
| `aircraft/`, `briefings/`, `checklists/` | Config: POH data (placeholder!), per-run briefing, checklist YAML |

## Status

TDD build order §10: steps 1–7 implemented. The scripted baseline completes a
nominal takeoff (RMS centerline deviation ~6 ft, Vy held within ~4 kt) and the
fault matrix behaves: engine roughness → monitor abort, HI drift → corridor
abort, mis-set altimeter → blocked at the instruments guard, rotation gust →
absorbed. The X-Plane adapter is written but untested against a live sim — run
`tools/xplane_smoke.py` first. Aircraft numbers are placeholders; verify
against the POH before trusting any run.
