"""Find how the camera image is turned (and mirrored) relative to the servo legs.

    PYTHONPATH=src python -m ballbot.tools.legcal

The controller assumes each leg lies in a fixed direction of the camera image (s1 = ch13 at 300 deg, s3 = ch14
at 60 deg, s2 = ch15 at 180 deg; image angles, x right, y down). The camera looks up through the plate, so the
real image can be rotated and mirrored. Hold the ball 2-3 cm from the centre towards leg 13, then 14, then 15
(lift it away between legs). The tool measures each direction and writes config/camera_map.json with the
rotation/mirror that maps image directions onto the directions the controller expects.
"""
import json
import math
import time
from pathlib import Path

import numpy as np

from ballbot.runtime.camera import Camera

EXPECTED = {"13": 300.0, "14": 60.0, "15": 180.0}   # where the controller's kinematics put each leg
OUT = Path(__file__).resolve().parents[3] / "config" / "camera_map.json"


def ang(dx, dy):
    return math.degrees(math.atan2(dy, dx)) % 360


def wrap(a):
    return (a + 180) % 360 - 180


def measure(cam, leg):
    print(f"[legcal] hold the ball 2-3 cm from the centre towards leg {leg} ...", flush=True)
    pts, since = [], None
    while True:
        x, y, ok = cam.coordinate(cam.take_picture())
        dx, dy = x - cam.center[0], y - cam.center[1]
        if ok and math.hypot(dx, dy) > 12:
            pts.append((dx, dy))
            since = since or time.time()
            if time.time() - since > 2.0:
                break
        else:
            pts, since = [], None
    dx, dy = np.median(np.array(pts[-40:]), axis=0)
    a = ang(dx, dy)
    print(f"[legcal] leg {leg}: ball at ({dx:+.0f},{dy:+.0f}) px from centre -> image angle {a:.0f} deg", flush=True)
    print("[legcal] lift the ball away ...", flush=True)
    gone = None
    while True:
        _, _, ok = cam.coordinate(cam.take_picture())
        if ok:
            gone = None
        else:
            gone = gone or time.time()
            if time.time() - gone > 1.0:
                return a


def fit(measured):
    """Best map a -> s*a + rot (s = +1 rotate, -1 mirror) from measured image angles to expected ones."""
    best = None
    for s in (1, -1):
        diffs = [wrap(EXPECTED[k] - s * measured[k]) for k in EXPECTED]
        rot = math.degrees(math.atan2(np.mean(np.sin(np.radians(diffs))), np.mean(np.cos(np.radians(diffs)))))
        res = [abs(wrap(EXPECTED[k] - (s * measured[k] + rot))) for k in EXPECTED]
        if best is None or max(res) < best[2]:
            best = (s, rot, max(res))
    return best


def main():
    cam = Camera()
    measured = {leg: measure(cam, leg) for leg in ("13", "14", "15")}
    s, rot, worst = fit(measured)
    out = {"mirror": s < 0, "rotate_deg": round(rot, 1), "worst_residual_deg": round(worst, 1),
           "measured_deg": {k: round(v, 1) for k, v in measured.items()}}
    OUT.write_text(json.dumps(out, indent=2) + "\n")
    print(f"[legcal] {'mirror + ' if s < 0 else ''}rotate {rot:.1f} deg, worst leg off by {worst:.1f} deg", flush=True)
    print(f"[legcal] wrote {OUT}", flush=True)
    cam.terminate()


if __name__ == "__main__":
    main()
