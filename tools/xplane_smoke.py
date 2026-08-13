"""Smoke test for the X-Plane 12 UDP adapter (TDD §8).

Run with X-Plane 12 up, aircraft on a runway:

    python tools/xplane_smoke.py

Prints 5 seconds of telemetry, wiggles the rudder, and confirms the deflection
is echoed back. Do not trust the adapter against a live sim until this passes.
"""

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from flight_harness.adapters.xplane import XPlaneAdapter
from flight_harness.state import Controls


def main() -> None:
    adapter = XPlaneAdapter()
    adapter.connect()
    print("subscribed; reading telemetry for 5 s ...")
    try:
        for i in range(10):
            time.sleep(0.5)
            t = adapter.read()
            print(f"  ias={t.ias_kt:5.1f} kt  hdg={t.heading_mag:5.1f}  "
                  f"agl={t.agl_ft:6.1f} ft  rpm={t.rpm:4.0f}  ground={t.on_ground}")

        print("wiggling rudder ...")
        c = Controls(mixture=1.0)
        for target in (0.5, -0.5, 0.0):
            c.rudder = target
            adapter.write_controls(c)
            time.sleep(0.5)
            observed = adapter.read().rudder_deflect
            status = "ok" if abs(observed - target) < 0.2 else "MISMATCH"
            print(f"  commanded {target:+.1f} observed {observed:+.2f}  [{status}]")
    finally:
        adapter.close()


if __name__ == "__main__":
    main()
