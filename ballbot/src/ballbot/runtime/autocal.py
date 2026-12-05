"""Startup calibration from the plate ring, with no ball on the plate (about 6 s).

The mechanism is not always placed the same way, so the values that depend on how it sits under the
camera are measured at every start instead of trusted from config/camera.json:

  setpoint      ring centre with the plate commanded level            -> cam.center / roi_center
  scale         plate_radius_mm / ring radius                         -> cam.mm_per_px
  rotation_deg  the plate is tilted 5 deg towards 6 kinematic directions; the ring moves towards the
                lowered side, so (image direction of the move) - (kinematic direction) = rotation_deg
  latency_s     delay that best explains the ring motion from the tilt commands (lagged least squares),
                logged only: a step probe gives 0.12 s where the closed-loop fit (ball acceleration and
                ring vs the running commands, which includes the frame's age in the loop) gives 0.18 s,
                and the predictor needs the latter; config/pid.json latency_s stays in charge

Each value is applied only when it passes its check; otherwise the config value stays and a warning is
printed. Results go to /tmp/ballbot_autocal.json. Plate level (servo offsets) is not measured here: the
ring cannot see gravity, only a rolling ball can.
"""
import json
import math
import time

import cv2
import numpy as np

PROBE_TILT_DEG = 5.0
PROBE_DIRS = (0, 60, 120, 180, 240, 300)       # kinematic frame: ch15 at 0, ch13 at 120, ch14 at 240
HOLD_LEVEL_S, HOLD_TILT_S = 0.45, 0.6
HEIGHT = 8.26                                   # main.py's plate height


def _circ_mean_deg(a):
    r = np.radians(a)
    return math.degrees(math.atan2(np.sin(r).mean(), np.cos(r).mean())) % 360.0


def _circ_spread_deg(a):
    r = np.radians(a)
    R = math.hypot(np.sin(r).mean(), np.cos(r).mean())
    return math.degrees(math.sqrt(max(-2.0 * math.log(max(R, 1e-9)), 0.0)))


def _frame(cam):
    img = cam.take_picture()
    t = time.perf_counter()
    cam.plate.update(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    return t, img


def run(cam, robot, latency, log=print):
    """latency: main.py's {"s": seconds} dict. Returns the result dict (also written to /tmp)."""
    out = {"applied": []}
    if cam.plate is None:
        log("[AUTOCAL] no plate_radius_mm in config/camera.json: skipped")
        return out
    robot.Goto_N_time_spherical(0.0, 0.0, HEIGHT)

    # 1. Rest: ring with the plate commanded level
    end = time.perf_counter() + 0.6
    while time.perf_counter() < end:
        _frame(cam)
    rest, balls = [], 0
    for _ in range(30):
        _, img = _frame(cam)
        if cam.plate.valid:
            rest.append((cam.plate.cx, cam.plate.cy, cam.plate.r))
        balls += int(cam.coordinate(img)[2])
    if len(rest) < 20:
        log(f"[AUTOCAL] ring found in {len(rest)}/30 frames: skipped, config values kept")
        return out
    rest = np.array(rest)
    cx, cy, r = rest.mean(axis=0)
    cx, cy, r = float(cx), float(cy), float(r)
    out.update(rest_center_px=[round(cx, 2), round(cy, 2)], ring_radius_px=round(r, 2),
               rest_jitter_px=round(float(np.hypot(*rest[:, :2].std(axis=0))), 2))
    cam.center = cam.roi_center = (int(round(cx)), int(round(cy)))
    cam.plate.r0 = r
    out["applied"].append("setpoint")
    scale = cam.plate_radius_mm / r
    out["mm_per_px"] = round(float(scale), 4)
    if abs(scale / cam.mm_per_px - 1) > 0.1:
        # detector sizes were set in px from the config scale; a big change needs camera.json measured again
        log(f"[AUTOCAL] WARN scale {scale:.3f} mm/px is >10% off config {cam.mm_per_px:.3f}: not applied")
    else:
        cam.mm_per_px = scale
        cam.roi_radius = cam.plate_radius_mm / scale
        out["applied"].append("mm_per_px")

    if not robot.hw_enabled or not robot.armed:
        log("[AUTOCAL] servos off: rotation and latency not probed")
        return _finish(out, cam, latency, log)
    if balls > 5:
        log("[AUTOCAL] a ball is on the plate: tilt probe skipped (take it off to calibrate rotation/latency)")
        return _finish(out, cam, latency, log)

    # 2. Tilt probe: level, tilt towards each direction, level ...
    rows = []                                     # t, ring x, y
    cmds = []                                     # t, ux, uy: tilt commands (kinematic frame), when issued
    shifts = []
    for d in PROBE_DIRS:
        for theta, hold in ((0.0, HOLD_LEVEL_S), (PROBE_TILT_DEG, HOLD_TILT_S)):
            s = math.sin(math.radians(theta))
            cmds.append((time.perf_counter(), s * math.cos(math.radians(d)), s * math.sin(math.radians(d))))
            robot.Goto_N_time_spherical(theta, float(d), HEIGHT)
            end = time.perf_counter() + hold
            tail = []
            while time.perf_counter() < end:
                t, _ = _frame(cam)
                if cam.plate.valid:
                    rows.append((t, cam.plate.cx, cam.plate.cy))
                    if theta > 0 and end - t < 0.25:
                        tail.append((cam.plate.cx - cx, cam.plate.cy - cy))
            if theta > 0 and len(tail) >= 5:
                mx, my = np.mean(tail, axis=0)
                shifts.append((d, math.hypot(mx, my), math.degrees(math.atan2(my, mx))))
    robot.Goto_N_time_spherical(0.0, 0.0, HEIGHT)

    # rotation: image direction of the ring's move minus the kinematic direction that was lowered
    if len(shifts) == len(PROBE_DIRS) and min(s[1] for s in shifts) > 3.0:
        rots = [(a - d) % 360.0 for d, _, a in shifts]
        rot, spread = _circ_mean_deg(rots), _circ_spread_deg(rots)
        gain = float(np.mean([s[1] for s in shifts])) / math.sin(math.radians(PROBE_TILT_DEG))
        out.update(rotation_deg=round(rot, 1), rotation_spread_deg=round(spread, 1),
                   ring_px_per_unit_tilt=round(gain, 1),
                   shifts=[{"dir": d, "px": round(m, 2), "image_deg": round(a, 1)} for d, m, a in shifts])
        if spread <= 15.0:
            cam.rotation_deg = rot
            out["applied"].append("rotation_deg")
        else:
            log(f"[AUTOCAL] WARN rotation spread {spread:.0f} deg > 15: rotation_deg kept at {cam.rotation_deg}")
    else:
        log(f"[AUTOCAL] WARN ring hardly moved ({[round(s[1], 1) for s in shifts]} px): rotation not measured")

    # latency: lag L that best explains ring motion as a linear function of the command L earlier
    if len(rows) > 100 and "rotation_deg" in out["applied"]:
        a, c = np.array(rows), np.array(cmds)
        ti = np.arange(a[0, 0], a[-1, 0], 0.01)
        P = np.c_[np.interp(ti, a[:, 0], a[:, 1]), np.interp(ti, a[:, 0], a[:, 2])]
        best = None
        for lag in np.arange(0.0, 0.41, 0.01):
            # command in force at ti - lag (step-wise: last command issued before that time)
            idx = np.searchsorted(c[:, 0], ti - lag, side="right") - 1
            ok = idx >= 0
            U = np.c_[c[idx[ok], 1], c[idx[ok], 2], np.ones(ok.sum())]
            M, *_ = np.linalg.lstsq(U, P[ok], rcond=None)
            res = ((P[ok] - U @ M) ** 2).sum() / ((P[ok] - P[ok].mean(axis=0)) ** 2).sum()
            if best is None or res < best[1]:
                best = (float(lag), float(res))
        lag, res = best
        out.update(latency_s=round(lag, 2), latency_fit_unexplained=round(res, 3))
        if not (0.03 <= lag <= 0.35 and res < 0.3):
            log(f"[AUTOCAL] WARN latency fit {lag:.2f} s (unexplained {res:.0%}) not plausible")
    return _finish(out, cam, latency, log)


def _finish(out, cam, latency, log):
    out["used"] = {"center_px": list(cam.center), "mm_per_px": round(float(cam.mm_per_px), 4),
                   "rotation_deg": round(cam.rotation_deg, 1), "latency_s": round(latency["s"], 3)}
    try:
        with open("/tmp/ballbot_autocal.json", "w") as f:
            json.dump(out, f, indent=2)
    except OSError:
        pass
    log(f"[AUTOCAL] applied {out['applied'] or 'nothing'}; using {out['used']}")
    for k in ("rest_jitter_px", "rotation_spread_deg", "ring_px_per_unit_tilt", "latency_fit_unexplained"):
        if k in out:
            log(f"[AUTOCAL]   {k} = {out[k]}")
    return out
