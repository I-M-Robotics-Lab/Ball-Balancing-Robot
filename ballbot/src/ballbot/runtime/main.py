# runtime/main.py (rewrite: fixed imports, correct init order, PID JSON only, live debug toggles)

import math
import threading
import time
import cv2
import signal
import numpy as np
import os
import json
from pathlib import Path
from dataclasses import dataclass

from .camera import Camera
from .controller import RobotController
from .robotKinematics import RobotKinematics
from .PID import PIDcontroller
from .debug_overlay import draw_legend
from . import autocal
from .trajectory import Trajectory

#-----------------------------
# FOR HEADLESS
#-----------------------------
HEADLESS = (os.environ.get("DISPLAY") is None) or (os.environ.get("SSH_CONNECTION") is not None)
# Optional override:
# export BALLBOT_HEADLESS=0 to force GUI
if os.environ.get("BALLBOT_HEADLESS") == "0":
    HEADLESS = False
if os.environ.get("BALLBOT_HEADLESS") == "1":
    HEADLESS = True

# ----------------------------
# Debug flags + monitor
# ----------------------------

@dataclass
class DebugFlags:
    master: bool = False
    cam: bool = False
    cam_mask: bool = False
    ctrl: bool = False
    pid: bool = False
    help: bool = False
    overlay: bool = True


class DebugMonitor:
    def __init__(self):
        self.last_loop_print = 0.0
        self.last_pid_print = 0.0
        self.last_valid = None

    def loop_update(self, *, valid, x, y, elapsed_ms, sleep_ms, period_s=2.0):
        now = time.time()

        # Print immediately on validity changes
        if self.last_valid is None or valid != self.last_valid:
            print(f"[VISION] valid={valid} x={x} y={y}", flush=True)
            self.last_valid = valid
            self.last_loop_print = now
            return

        # Periodic heartbeat
        if now - self.last_loop_print >= period_s:
            print(
                f"[LOOP] valid={valid} x={x} y={y} elapsed={elapsed_ms:.1f}ms sleep={sleep_ms:.1f}ms",
                flush=True,
            )
            self.last_loop_print = now

    def pid_update(self, *, theta, phi, valid, period_s=0.5):
        now = time.time()
        if now - self.last_pid_print >= period_s:
            print(f"[PID] theta={theta:.2f} phi={phi:.1f} valid={valid}", flush=True)
            self.last_pid_print = now


dbg = DebugFlags()
mon = DebugMonitor()

# Headless runs have no key presses to turn the debug prints on: BALLBOT_DEBUG=1 starts with
# the vision heartbeat and PID prints enabled.
if os.environ.get("BALLBOT_DEBUG") == "1":
    dbg.master = dbg.cam = dbg.pid = True


# ----------------------------
# PID config (JSON) loader
# ----------------------------

REPO_ROOT = Path(__file__).resolve().parents[3]
# latency_s: camera exposure + readout + processing + servo response. The ball keeps rolling meanwhile, so the
# controller acts on where the Kalman filter says the ball will be latency_s from now, not where it was seen.
# pred_gain / plant_accel_mm_s2: the predictor also integrates the tilt commands already sent but not yet acting
# (see predict()). plant_accel_mm_s2 = ball acceleration per unit sin(tilt) as measured on this rig (well below
# g*5/7); pred_gain scales that term, 0 = ball velocity extrapolation only.
PID_DEFAULTS = {"kp": 0.0063, "ki": 0.00005, "kd": 0.006025, "alpha": 0.65, "beta": 0.3, "latency_s": 0.08,
                "pred_gain": 0.0, "plant_accel_mm_s2": 1200.0}
PID_PATH = os.getenv("BALLBOT_PID", str(REPO_ROOT / "config" / "pid.json"))


def load_pid(path: str, defaults: dict) -> dict:
    p = Path(path)
    if not p.exists():
        print(f"[PID] file not found: {p} — using defaults", flush=True)
        return defaults.copy()
    try:
        data = json.loads(p.read_text())
        out = defaults.copy()
        for k in defaults.keys():
            if k in data:
                out[k] = float(data[k])
        return out
    except Exception as e:
        print(f"[PID] failed to read {p}: {e} — using defaults", flush=True)
        return defaults.copy()


# ----------------------------
# Initialize subsystems (order matters)
# ----------------------------

cam = Camera()
model = RobotKinematics()
robot = RobotController(model)   # calibration.json auto-loads inside controller
robot.arm()

pid_cfg = load_pid(PID_PATH, PID_DEFAULTS)
kp, ki, kd = pid_cfg["kp"], pid_cfg["ki"], pid_cfg["kd"]
alpha, beta = pid_cfg["alpha"], pid_cfg["beta"]

print(f"[PID] kp={kp} ki={ki} kd={kd} alpha={alpha} beta={beta}", flush=True)

PID = PIDcontroller(kp, ki, kd, alpha, beta, max_theta=model.maxtheta, conversion="tanh")


latency = {"s": pid_cfg["latency_s"]}
predictor = {"gain": pid_cfg["pred_gain"], "accel": pid_cfg["plant_accel_mm_s2"]}
print(f"[PID] predictor gain {predictor['gain']} plant accel {predictor['accel']:.0f} mm/s^2", flush=True)
print(f"[PID] latency compensation {latency['s'] * 1000:.0f} ms", flush=True)


def _watch_pid_file(period_s=1.0):
    """Apply edits to config/pid.json while running, so gains can be tuned without a restart."""
    p = Path(PID_PATH)
    last = p.stat().st_mtime if p.exists() else None
    while True:
        time.sleep(period_s)
        try:
            m = p.stat().st_mtime
        except OSError:
            continue
        if m == last:
            continue
        last = m
        cfg = load_pid(PID_PATH, PID_DEFAULTS)
        PID.kp, PID.ki, PID.kd = cfg["kp"], cfg["ki"], cfg["kd"]
        PID.alpha, PID.beta = cfg["alpha"], cfg["beta"]
        latency["s"] = cfg["latency_s"]
        predictor["gain"], predictor["accel"] = cfg["pred_gain"], cfg["plant_accel_mm_s2"]
        print(f"[PID] reloaded kp={PID.kp} ki={PID.ki} kd={PID.kd} alpha={PID.alpha} beta={PID.beta} "
              f"latency_s={latency['s']} pred_gain={predictor['gain']} plant_accel={predictor['accel']}", flush=True)


threading.Thread(target=_watch_pid_file, daemon=True).start()


def _watch_calibration_file(period_s=1.0):
    """Apply edits to config/calibration.json while running, so the plate can be levelled (servo offsets)
    without a restart. A file that fails to parse is reported and the current calibration is kept."""
    from .controller import load_calibration, _ensure_fields
    p = Path(robot.calibration_file)
    if not p.exists():
        return
    last = p.stat().st_mtime
    while True:
        time.sleep(period_s)
        try:
            m = p.stat().st_mtime
        except OSError:
            continue
        if m == last:
            continue
        last = m
        try:
            cal = _ensure_fields(load_calibration(p))
        except Exception as e:
            print(f"[CAL] reload failed, keeping the current calibration: {e}", flush=True)
            continue
        robot.cal = cal          # read on every servo command
        print("[CAL] reloaded offsets: " + " ".join(f"{k}={cal[k]['offset']}" for k in ("s1", "s2", "s3")), flush=True)


threading.Thread(target=_watch_calibration_file, daemon=True).start()

# Ensure subsystems start quiet (foreground keys toggle these)
cam.debug = False
cam.debug_mask = False
robot.debug = False


# ----------------------------
# Shared state / threads
# ----------------------------

latest_frame = None
frame_lock = threading.Lock()

preview_frame = None
preview_lock = threading.Lock()

running = True
mask_windows_open = False

# Startup calibration from the plate ring (setpoint, scale, rotation, latency); BALLBOT_AUTOCAL=0 skips it.
# It needs an empty plate; with a ball on it only the setpoint and scale are measured.
if os.environ.get("BALLBOT_AUTOCAL", "1") == "1":
    print("[AUTOCAL] measuring the plate ring (keep the plate empty, ~6 s)", flush=True)
    autocal.run(cam, robot, latency, log=lambda m: print(m, flush=True))

# State
x, y = cam.center
x_t, y_t = cam.center   # plate centre in the camera frame

# Moving setpoint (centre hold / circle runs), driven by config/trajectory.json or GET /circle
traj = Trajectory(os.getenv("BALLBOT_TRAJ", str(REPO_ROOT / "config" / "trajectory.json")),
                  log=lambda m: print(m, flush=True))
# BALLBOT_MODE: what this run demonstrates. balance = hold the ball at the centre (default); circle = balance
# until the ball is still, count down 3, 2, 1, then roll it round the circle (config/trajectory.json) and come
# back to the centre. scripts/demo.sh sets it.
RUN_MODE = os.environ.get("BALLBOT_MODE", "balance")
if RUN_MODE == "circle":
    traj.start()
elif RUN_MODE != "balance":
    raise SystemExit(f"[MODE] unknown BALLBOT_MODE={RUN_MODE!r} (balance | circle)")
print(f"[MODE] {RUN_MODE}", flush=True)


# BALLBOT_TRACE=path.csv: one line per control step (time, valid, measured x/y, predicted x/y, velocity, tilt)
trace_file = None
if os.environ.get("BALLBOT_TRACE"):
    trace_file = open(os.environ["BALLBOT_TRACE"], "w", buffering=1)
    trace_file.write("t,valid,x,y,xp,yp,vx,vy,theta,phi,plate_ok,plate_x,plate_y,plate_r\n")


def plate_cols():
    p = cam.plate
    if p is None:
        return "0,,,"
    return f"{int(p.valid)},{p.cx:.2f},{p.cy:.2f},{p.r:.2f}"


# Tilt commands sent, as (time, ux, uy): sin(tilt) along the commanded downhill direction, image axes.
cmd_hist = []


def predict(x, y, vel, now):
    """Where the ball will be, and how fast, when a command sent now starts acting (latency_s from now).

    The plate obeys the commands latency_s late, so over the next latency_s the ball is driven by the
    commands of the last latency_s, which are known: a(s) = A * u(s - tau). Integrated exactly over the
    piecewise-constant command history:
        v(t+tau) = v + A * sum u_i * d_i
        x(t+tau) = x + v*tau + A * sum u_i * ((t - a_i)^2 - (t - b_i)^2) / 2
    for the command segments [a_i, b_i] inside [t - tau, t]. With A = 0 this is the old constant-velocity
    extrapolation, which only adds damping and cannot cancel the delay. A (plant_accel_mm_s2 * pred_gain) must
    not exceed the real plant gain: an overestimate feeds the commands back too strongly."""
    tau = latency["s"]
    A = predictor["gain"] * predictor["accel"] / cam.mm_per_px         # px/s^2 per unit sin(tilt)
    dvx = dvy = dpx = dpy = 0.0
    if A > 0:
        start = now - tau
        for i, (ti, ux, uy) in enumerate(cmd_hist):
            a = max(ti, start)
            b = cmd_hist[i + 1][0] if i + 1 < len(cmd_hist) else now
            if b <= a:
                continue
            w = ((now - a) ** 2 - (now - b) ** 2) / 2
            dvx += ux * (b - a); dvy += uy * (b - a)
            dpx += ux * w; dpy += uy * w
    vx, vy = vel
    return (x + vx * tau + A * dpx, y + vy * tau + A * dpy), (vx + A * dvx, vy + A * dvy)


def update_robot_pos(x_t, y_t, x, y, valid):
    raw_x, raw_y = x, y
    now = time.perf_counter()
    vel = cam.ball_velocity if (valid and hasattr(cam, "ball_velocity")) else None   # Kalman velocity, px/s
    if vel is not None:
        (x, y), vel = predict(x, y, vel, now)
    stream_state.update(pred=(x, y) if vel is not None else None)
    # The PID works in mm (config/pid.json gains are per mm), so a new camera scale needs no retuning
    k = cam.mm_per_px
    vel_mm = (vel[0] * k, vel[1] * k) if vel is not None else None
    # Setpoint: the trajectory's reference at the time this command acts (the prediction's time), as an
    # offset from the plate centre. The D term gets the velocity error, so a moving setpoint is not braked.
    traj.step(now, ((raw_x - x_t) * k, (raw_y - y_t) * k), vel_mm, valid)
    (rx, ry), (rvx, rvy), (rax, ray) = traj.reference(now + latency["s"])
    stream_state.update(ref=(x_t + rx / k, y_t + ry / k) if traj.state in ("circle", "exit") else None)
    d_err = (vel_mm[0] - rvx, vel_mm[1] - rvy) if vel_mm is not None else None
    theta, phi_img = PID.pid((x_t * k + rx, y_t * k + ry), (x * k, y * k), valid=valid, velocity=d_err)
    # PID tilt as sin(tilt) along the downhill direction (image axes): phi_img is the image direction of the
    # ball from the setpoint, and the side to lower is opposite it.
    s = math.sin(math.radians(theta))
    ux, uy = -s * math.cos(math.radians(phi_img)), -s * math.sin(math.radians(phi_img))
    # Feedforward: the tilt that gives the reference's acceleration on this plant (ball acceleration per unit
    # sin(tilt) = plant_accel_mm_s2), e.g. the pull towards the centre that keeps the ball on a circle
    if valid:
        g = traj.ff_gain() / predictor["accel"]
        ux, uy = ux + g * rax, uy + g * ray
    s_max = math.sin(math.radians(model.maxtheta))
    s = math.hypot(ux, uy)
    if s > s_max:
        ux, uy, s = ux * s_max / s, uy * s_max / s, s_max
    theta = math.degrees(math.asin(s))
    # The kinematics take phi = the side to lower in their own frame (servo s2 / channel 15 at 0 deg, s1 at 120,
    # s3 at 240), which is the image direction minus rotation_deg.
    phi = (math.degrees(math.atan2(uy, ux)) - cam.rotation_deg) % 360.0 if s > 1e-6 else 0.0
    cmd_hist.append((now, ux, uy))
    while len(cmd_hist) > 2 and cmd_hist[1][0] < now - latency["s"] - 0.05:
        cmd_hist.pop(0)
    if trace_file is not None:
        v = vel or (0.0, 0.0)
        trace_file.write(f"{time.perf_counter():.4f},{int(valid)},{raw_x},{raw_y},{x:.2f},{y:.2f},"
                         f"{v[0]:.1f},{v[1]:.1f},{theta:.3f},{phi:.1f},{plate_cols()}\n")
    stream_state.update(valid=valid, theta=theta, phi=phi)
    robot.Goto_N_time_spherical(theta, phi, 8.26)

    if dbg.master and dbg.pid:
        mon.pid_update(theta=theta, phi=phi, valid=valid)


def capture():
    global latest_frame
    hz = 60
    period = 1.0 / hz

    while running:
        t0 = time.perf_counter()
        frame = cam.take_picture()
        with frame_lock:
            latest_frame = frame
        dt = time.perf_counter() - t0
        sleep_time = period - dt
        if sleep_time > 0:
            time.sleep(sleep_time)


def process():
    global x, y, preview_frame
    hz = 50
    period = 1.0 / hz
    preview_div = 5  # ~10 fps preview
    count = 0

    while running:
        loop_start = time.perf_counter()

        with frame_lock:
            frame_copy = None if latest_frame is None else latest_frame.copy()

        if frame_copy is None:
            time.sleep(0.001)
            continue

        # Vision
        x, y, valid = cam.coordinate(frame_copy)
        if count % 25 == 0:
            traj.read_config()         # config/trajectory.json edits (a stat call; the file is read on change)

        # Control
        update_robot_pos(x_t, y_t, x, y, valid)

        elapsed = time.perf_counter() - loop_start
        sleep_time = period - elapsed

        # Preview handoff
        count += 1
        if count % preview_div == 0:
            with preview_lock:
                preview_frame = frame_copy.copy()

        # Loop debug
        if dbg.master and dbg.cam:
            mon.loop_update(
                valid=valid,
                x=x, y=y,
                elapsed_ms=elapsed * 1000,
                sleep_ms=max(sleep_time, 0) * 1000,
                period_s=2.0,
            )

        if sleep_time > 0:
            time.sleep(sleep_time)


# ----------------------------
# Browser preview (BALLBOT_STREAM_PORT, e.g. 8000): the camera belongs to this process while it
# runs, so tools.liveview cannot show it; this serves the same preview frames instead.
# ----------------------------

def start_stream(port):
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    def annotated():
        with preview_lock:
            pf = None if preview_frame is None else preview_frame.copy()
        if pf is None:
            return None
        big = cv2.resize(pf, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST)
        cv2.drawMarker(big, (x_t * 4, y_t * 4), (255, 255, 0), cv2.MARKER_TILTED_CROSS, 24, 2)
        if traj.state in ("settle", "countdown", "circle", "exit"):   # yellow: the circle to follow
            R = traj.cfg["radius_mm"] / cam.mm_per_px
            cv2.circle(big, (x_t * 4, y_t * 4), int(R * 4), (0, 255, 255), 1)
        ref = stream_state.get("ref")
        if ref:                                          # yellow dot: where the setpoint is now
            cv2.circle(big, (int(ref[0] * 4), int(ref[1] * 4)), 9, (0, 255, 255), -1)
        p = cam.plate
        if p is not None and p.valid:                    # magenta: the ring as tracked this frame
            cv2.circle(big, (int(p.cx * 4), int(p.cy * 4)), int(p.r * 4), (255, 0, 255), 2)
            cv2.drawMarker(big, (int(p.cx * 4), int(p.cy * 4)), (255, 0, 255), cv2.MARKER_CROSS, 16, 2)
        valid = stream_state["valid"]
        color = (0, 255, 0) if valid else (0, 0, 255)          # BGR
        if valid and cam.detector in ("hough", "shape"):
            cv2.circle(big, (x * 4, y * 4), int(cam.last_radius * 4), color, 3)
        cv2.drawMarker(big, (x * 4, y * 4), color, cv2.MARKER_CROSS, 30, 3)
        theta, phi = stream_state["theta"], stream_state["phi"]
        pred = stream_state.get("pred")
        if valid and pred:                              # where the controller thinks the ball will be
            cv2.circle(big, (int(pred[0] * 4), int(pred[1] * 4)), 8, (255, 0, 255), -1)
            cv2.line(big, (x * 4, y * 4), (int(pred[0] * 4), int(pred[1] * 4)), (255, 0, 255), 2)
        win = getattr(cam, "_dbg_window", None)          # where the tracker searched this frame
        if win:
            cv2.rectangle(big, (win[0] * 4, win[1] * 4), (win[2] * 4 - 1, win[3] * 4 - 1), (120, 120, 120), 1)
        if valid:
            bx, by = x * 4, y * 4
            # green: where we want the ball to go (towards the setpoint)
            gx, gy = ref if ref else (x_t, y_t)
            dx, dy = gx - x, gy - y
            n = math.hypot(dx, dy)
            if n > 2:
                cv2.arrowedLine(big, (bx, by), (int(bx + 120 * dx / n), int(by + 120 * dy / n)),
                                (0, 255, 0), 4, tipLength=0.25)
            # orange: downhill direction of the commanded tilt = where the plate pushes the ball: the lowered
            # side (phi, kinematics frame) drawn in the image
            if theta > 0.2:
                a = math.radians(phi + cam.rotation_deg)
                L = 25 * theta
                cv2.arrowedLine(big, (bx, by), (int(bx + L * math.cos(a)), int(by + L * math.sin(a))),
                                (0, 165, 255), 3, tipLength=0.25)
        cv2.putText(big, f"camera {cam.fps:.1f} fps", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (230, 230, 230), 2)
        cv2.putText(big, f"x={x} y={y} {'OK' if valid else 'NO BALL'}  tilt={theta:.1f} deg dir={phi:.0f}",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
        cv2.putText(big, "green = want ball to go   orange = plate pushes ball", (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (230, 230, 230), 2)
        msg = traj.message
        if traj.state == "countdown":                    # big 3, 2, 1 in the middle
            (tw, th), _ = cv2.getTextSize(msg, cv2.FONT_HERSHEY_DUPLEX, 8, 14)
            org = (big.shape[1] // 2 - tw // 2, big.shape[0] // 2 + th // 2)
            cv2.putText(big, msg, org, cv2.FONT_HERSHEY_DUPLEX, 8, (0, 0, 0), 24)
            cv2.putText(big, msg, org, cv2.FONT_HERSHEY_DUPLEX, 8, (0, 255, 255), 14)
        elif msg:
            last = traj.lap_stats[-1] if traj.lap_stats else None
            if last and traj.state in ("circle", "exit", "center"):
                msg += f"   last lap r={last[1]:.1f} mm rms={last[2]:.1f}"
            cv2.putText(big, msg, (10, big.shape[0] - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 5)
            cv2.putText(big, msg, (10, big.shape[0] - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
        return cv2.imencode(".jpg", big, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                self.end_headers()
                while running:
                    jpg = annotated()
                    if jpg:
                        try:
                            self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                        except (BrokenPipeError, ConnectionResetError):
                            return           # the viewer closed the page: end this stream
                    time.sleep(0.2)          # 5 fps preview: leave the CPU to the control loop
                return
            if self.path == "/frame.jpg":
                body, ctype = annotated() or b"", "image/jpeg"
            elif self.path in ("/circle", "/center"):
                if self.path == "/circle":
                    traj.start()
                else:
                    traj.stop("/center")
                body, ctype = f"{traj.state}\n".encode(), "text/plain"
            else:
                body, ctype = (b'<html><body style="margin:0;background:#111;text-align:center;color:#ddd;font:16px sans-serif">'
                               b'<div style="padding:6px"><button onclick="fetch(\'/circle\')" style="font-size:18px">'
                               b'Start circle (3, 2, 1)</button> <button onclick="fetch(\'/center\')" '
                               b'style="font-size:18px">Back to centre</button></div>'
                               b'<img src="/stream" style="max-width:100vw;max-height:92vh"></body></html>'), "text/html"
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.end_headers()
            self.wfile.write(body)

    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"[STREAM] preview at http://0.0.0.0:{port}", flush=True)


stream_state = {"valid": False, "theta": 0.0, "phi": 0.0, "pred": None}
if os.environ.get("BALLBOT_STREAM_PORT"):
    start_stream(int(os.environ["BALLBOT_STREAM_PORT"]))


# ----------------------------
# Shutdown handling
# ----------------------------

def _request_shutdown(signum, frame):
    global running
    print(f"\n[INFO] Signal {signum} received. Shutting down...", flush=True)
    running = False


signal.signal(signal.SIGTERM, _request_shutdown)
signal.signal(signal.SIGINT, _request_shutdown)


# ----------------------------
# Run
# ----------------------------

threading.Thread(target=capture, daemon=True).start()
threading.Thread(target=process, daemon=True).start()
time.sleep(0.5)

print("=" * 60)
print("[INFO] Robot running. Keys: q=quit  t=master  h=help  o=overlay", flush=True)
print("[INFO] When master ON: c=camera  m=mask  r=controller  p=pid", flush=True)
print("=" * 60, flush=True)

try:
    while running:
        # --- Only do OpenCV preview + key polling if GUI is available ---
        if not HEADLESS:
            with preview_lock:
                pf = None if preview_frame is None else preview_frame.copy()

            if pf is not None:
                cam.display_draw(pf, (x, y))
                if dbg.overlay and (dbg.master or dbg.help):
                    draw_legend(pf, dbg)
                cv2.imshow("Tracked Output", pf)

            key = cv2.waitKey(1) & 0xFF

            # mask windows logic only makes sense with GUI
            want_mask = (dbg.master and dbg.cam_mask)
            if want_mask:
                if not mask_windows_open:
                    cv2.namedWindow("mask_dilated", cv2.WINDOW_NORMAL)
                    cv2.namedWindow("grey", cv2.WINDOW_NORMAL)
                    mask_windows_open = True

                m = getattr(cam, "_dbg_mask", None)
                g = getattr(cam, "_dbg_gray", None)
                if m is not None:
                    cv2.imshow("mask_dilated", m)
                if g is not None:
                    cv2.imshow("grey", g)
            else:
                if mask_windows_open:
                    cv2.destroyWindow("mask_dilated")
                    cv2.destroyWindow("grey")
                    mask_windows_open = False

            # handle keys (same as you already have)
            if key == ord("q"):
                break
            if key == ord("h"):
                dbg.help = not dbg.help
                print(f"[DEBUG] help={'ON' if dbg.help else 'OFF'}", flush=True)
            if key == ord("o"):
                dbg.overlay = not dbg.overlay
                print(f"[DEBUG] overlay={'ON' if dbg.overlay else 'OFF'}", flush=True)
            if key == ord("t"):
                dbg.master = not dbg.master
                print(f"[DEBUG] master={'ON' if dbg.master else 'OFF'}", flush=True)
                if not dbg.master:
                    dbg.cam = dbg.cam_mask = dbg.ctrl = dbg.pid = False
                    dbg.help = False
                    cam.debug = cam.debug_mask = False
                    robot.debug = False
            elif dbg.master:
                if key == ord("c"):
                    dbg.cam = not dbg.cam
                    cam.debug = dbg.cam
                elif key == ord("m"):
                    dbg.cam_mask = not dbg.cam_mask
                    cam.debug_mask = dbg.cam_mask
                elif key == ord("r"):
                    dbg.ctrl = not dbg.ctrl
                    robot.debug = dbg.ctrl
                elif key == ord("p"):
                    dbg.pid = not dbg.pid

        else:
            # Headless mode: no imshow / no waitKey.
            # Just keep the robot running and print a heartbeat.
            time.sleep(0.25)

except KeyboardInterrupt:
    print("\n[INFO] Ctrl+C received. Exiting...", flush=True)


finally:
    running = False
    time.sleep(0.05)
    if not HEADLESS:
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
    robot.disarm()
    cam.terminate()
    print("[INFO] Robot disarmed. Camera closed. Bye.", flush=True)
