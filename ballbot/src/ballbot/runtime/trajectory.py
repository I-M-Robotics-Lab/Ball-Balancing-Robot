"""Moving setpoint: hold the ball at the centre, or roll it round a circle (goal 2: 10 laps at 5 cm radius).

States:
  center     hold the plate centre (the default)
  settle     a circle run was asked for: hold the centre until the ball has stayed still near it
  countdown  3, 2, 1 on the stream, still holding the centre
  circle     the setpoint runs round the circle; the radius grows from 0 to radius_mm over ramp_s (so the ball is
             not jerked off the centre), laps are counted from the ball's own angle round the centre
  exit       after `laps` laps the radius shrinks back to 0 over ramp_s, then back to center

The controller asks for the reference at the time its command will act (now + latency): position, velocity and
acceleration. The acceleration becomes a feedforward tilt (main.py): rolling in a circle needs a constant pull
towards the centre (omega^2 r), and without it the PID would only follow a lag behind.

A run starts when config/trajectory.json changes to "mode": "circle" (or GET /circle on the stream page). The
file is read when it changes, like pid.json; units are mm and s, image axes (direction 1 = counter-clockwise on
the stream, which looks from below).
"""
import json
import math
import time
from pathlib import Path

DEFAULTS = {"mode": "center", "radius_mm": 50.0, "period_s": 4.0, "laps": 10, "direction": 1,
            "ramp_s": 3.0, "ff_gain": 1.0, "settle_mm": 5.0, "settle_speed_mm_s": 20.0, "settle_s": 1.5,
            "countdown_s": 3.0, "lost_abort_s": 0.6, "adapt": 0.7, "max_radius_mm": 55.0}


def _smooth(s):
    """0 -> 1 with zero slope at both ends (smoothstep)."""
    s = min(max(s, 0.0), 1.0)
    return s * s * (3 - 2 * s)


class Trajectory:
    def __init__(self, path, log=print):
        self.path = Path(path)
        self.log = log
        self.cfg = dict(DEFAULTS)
        self._mtime = None
        self.state = "center"
        self.t0 = None              # start of the current state
        self.phase0 = 0.0           # setpoint angle at the start of the circle
        self.still_since = None
        self.lost_since = None
        self.laps_done = 0
        self._ang_prev = None
        self._ang_total = 0.0
        self._lap_xy = []           # ball offsets from the centre during the current lap, mm
        self.lap_stats = []         # (lap, mean r, rms of r - radius) per finished lap
        self.message = ""
        self._exit_phase = 0.0
        # Learned per lap and kept between runs: the ball settles on a circle that is a few mm smaller than the
        # setpoint's and off-centre (velocity-estimate lag, plate level, plant gain). The setpoint circle is moved
        # and resized by what the last lap missed, so the ball's own circle converges on the asked one.
        # The lap result sets a target; the setpoint walks to it at CORR_RATE so the reference never jumps.
        self.r_corr = 0.0
        self.c_corr = (0.0, 0.0)
        self._r_goal = 0.0
        self._c_goal = (0.0, 0.0)
        self._last_step = None
        self.read_config(force=True)

    # ---- config ----------------------------------------------------------------------------------------------
    def read_config(self, force=False):
        try:
            m = self.path.stat().st_mtime
        except OSError:
            return
        if not force and m == self._mtime:
            return
        self._mtime = m
        try:
            data = json.loads(self.path.read_text())
        except Exception as e:
            self.log(f"[TRAJ] {self.path} unreadable, keeping the current settings: {e}")
            return
        cfg = dict(DEFAULTS)
        for k, v in data.items():
            if k in DEFAULTS:
                cfg[k] = v if isinstance(DEFAULTS[k], str) else type(DEFAULTS[k])(v)
        changed = cfg["mode"] != self.cfg["mode"]
        self.cfg = cfg
        self.log(f"[TRAJ] config {cfg}")
        # Only a change of mode starts or stops a run, so other values can be tuned while it runs
        if changed or force:
            if cfg["mode"] == "circle":
                self.start()
            elif not force:
                self.stop("mode center")

    def start(self):
        if self.state in ("settle", "countdown", "circle"):
            return
        self._enter("settle")
        self.still_since = None
        self.log("[TRAJ] circle run asked: holding the centre until the ball is still")

    def stop(self, why):
        if self.state in ("settle", "countdown"):
            self._enter("center")
        elif self.state == "circle":
            self._to_exit(time.perf_counter())
        self.log(f"[TRAJ] stop ({why})")

    def _to_exit(self, now):
        self._exit_phase = self.phase0 + self._omega() * (now - self.t0)
        self._enter("exit", now)

    def _enter(self, state, now=None):
        self.state = state
        self.t0 = time.perf_counter() if now is None else now

    CORR_RATE = 8.0             # mm/s

    def _walk_corrections(self, now):
        dt = 0.0 if self._last_step is None else min(now - self._last_step, 0.1)
        self._last_step = now
        m = self.CORR_RATE * dt
        self.r_corr += min(max(self._r_goal - self.r_corr, -m), m)
        dx, dy = self._c_goal[0] - self.c_corr[0], self._c_goal[1] - self.c_corr[1]
        n = math.hypot(dx, dy)
        k = 1.0 if n <= m else m / n
        self.c_corr = (self.c_corr[0] + k * dx, self.c_corr[1] + k * dy)

    def ff_gain(self):
        return self.cfg["ff_gain"]

    # ---- reference -------------------------------------------------------------------------------------------
    def _omega(self):
        return self.cfg["direction"] * 2 * math.pi / self.cfg["period_s"]

    def _pos(self, t):
        """Setpoint offset from the centre (mm) at time t."""
        c = self.cfg
        if self.state == "circle":
            r = self._radius() * _smooth((t - self.t0) / c["ramp_s"])
            a = self.phase0 + self._omega() * (t - self.t0)
        elif self.state == "exit":
            r = self._radius() * (1 - _smooth((t - self.t0) / c["ramp_s"]))
            a = self._exit_phase + self._omega() * (t - self.t0)
        else:
            return 0.0, 0.0
        return self.c_corr[0] + r * math.cos(a), self.c_corr[1] + r * math.sin(a)

    def _radius(self):
        return min(self.cfg["radius_mm"] + self.r_corr, self.cfg["max_radius_mm"])

    def reference(self, t):
        """Position, velocity, acceleration of the setpoint at time t, offsets from the centre in mm."""
        if self.state not in ("circle", "exit"):
            return (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)
        h = 0.01
        p0, pm, pp = self._pos(t), self._pos(t - h), self._pos(t + h)
        v = ((pp[0] - pm[0]) / (2 * h), (pp[1] - pm[1]) / (2 * h))
        a = ((pp[0] - 2 * p0[0] + pm[0]) / (h * h), (pp[1] - 2 * p0[1] + pm[1]) / (h * h))
        return p0, v, a

    # ---- state machine, once per control step ----------------------------------------------------------------
    def step(self, now, ball_mm, vel_mm, valid):
        """ball_mm: the measured ball offset from the centre (mm); vel_mm its velocity (mm/s)."""
        c = self.cfg
        self._walk_corrections(now)
        if self.state == "settle" and not valid:      # no ball yet (e.g. just started): keep waiting for one
            self.still_since = None
            self.message = "waiting for the ball..."
            return
        if self.state in ("countdown", "circle"):
            if not valid:
                self.lost_since = self.lost_since or now
                if now - self.lost_since > c["lost_abort_s"]:
                    self.log(f"[TRAJ] ball lost for {c['lost_abort_s']} s in {self.state}: back to the centre")
                    self.lost_since = None
                    self._enter("center", now)
                    self._write_mode("center")
                return
            self.lost_since = None

        if self.state == "settle":
            d = math.hypot(*ball_mm)
            sp = math.hypot(*vel_mm) if vel_mm else 0.0
            if d <= c["settle_mm"] and sp <= c["settle_speed_mm_s"]:
                self.still_since = self.still_since or now
                if now - self.still_since >= c["settle_s"]:
                    self.log(f"[TRAJ] ball still at {d:.1f} mm from the centre: countdown")
                    self._enter("countdown", now)
            else:
                self.still_since = None
            self.message = "balancing at the centre..."
        elif self.state == "countdown":
            left = c["countdown_s"] - (now - self.t0)
            if left <= 0:
                self.phase0 = math.atan2(ball_mm[1], ball_mm[0]) if math.hypot(*ball_mm) > 1.0 else 0.0
                self._enter("circle", now)
                self.laps_done, self._ang_prev, self._ang_total, self._lap_xy = 0, None, 0.0, []
                self.lap_stats = []
                self.log(f"[TRAJ] GO: {c['laps']} laps, radius {c['radius_mm']} mm, period {c['period_s']} s")
            self.message = str(max(1, math.ceil(left)))
        elif self.state == "circle":
            self._count(now, ball_mm)
            if self.laps_done >= c["laps"]:
                self.log(f"[TRAJ] {self.laps_done} laps done: back to the centre")
                self._to_exit(now)
                self._write_mode("center")
            self.message = f"lap {self.laps_done}/{c['laps']}"
        elif self.state == "exit":
            if now - self.t0 >= c["ramp_s"]:
                self._enter("center", now)
                self._summary()
            self.message = f"done: {self.laps_done} laps"
        else:
            self.message = ""

    def _count(self, now, ball_mm):
        c = self.cfg
        r = math.hypot(*ball_mm)
        if now - self.t0 < c["ramp_s"]:          # radius still growing: laps count from the full circle
            self._ang_prev = math.atan2(ball_mm[1], ball_mm[0])
            return
        self._lap_xy.append(ball_mm)
        if r < 10.0:                              # too close to the centre for a meaningful angle
            return
        a = math.atan2(ball_mm[1], ball_mm[0])
        if self._ang_prev is not None:
            d = (a - self._ang_prev + math.pi) % (2 * math.pi) - math.pi
            self._ang_total += d * c["direction"]
        self._ang_prev = a
        if self._ang_total >= 2 * math.pi * (self.laps_done + 1):
            self.laps_done += 1
            xy = self._lap_xy
            rs = [math.hypot(px, py) for px, py in xy]
            mean = sum(rs) / len(rs)
            rms = math.sqrt(sum((x - c["radius_mm"]) ** 2 for x in rs) / len(rs))
            self.lap_stats.append((self.laps_done, mean, rms))
            # The ball's own circle this lap: its centre is the mean position over the lap, its radius the mean
            # distance from that centre. Move the setpoint circle by what was missed (adapt = fraction per lap).
            ox = sum(p[0] for p in xy) / len(xy)
            oy = sum(p[1] for p in xy) / len(xy)
            rb = sum(math.hypot(px - ox, py - oy) for px, py in xy) / len(xy)
            g = c["adapt"]
            self._r_goal = min(max(self._r_goal + g * (c["radius_mm"] - rb), -15.0), 15.0)
            cx, cy = self._c_goal[0] - g * ox, self._c_goal[1] - g * oy
            n = math.hypot(cx, cy)
            self._c_goal = (cx, cy) if n <= 10.0 else (cx * 10.0 / n, cy * 10.0 / n)
            self.log(f"[TRAJ] lap {self.laps_done}: mean radius {mean:.1f} mm, rms error {rms:.1f} mm, "
                     f"min {min(rs):.1f} max {max(rs):.1f}; ball circle r {rb:.1f} centre ({ox:+.1f},{oy:+.1f}) "
                     f"-> setpoint r {min(c['radius_mm'] + self._r_goal, c['max_radius_mm']):.1f} "
                     f"centre ({self._c_goal[0]:+.1f},{self._c_goal[1]:+.1f})")
            self._lap_xy = []

    def _summary(self):
        if self.lap_stats:
            m = sum(s[1] for s in self.lap_stats) / len(self.lap_stats)
            e = math.sqrt(sum(s[2] ** 2 for s in self.lap_stats) / len(self.lap_stats))
            self.log(f"[TRAJ] run done: {len(self.lap_stats)} laps, mean radius {m:.1f} mm, rms error {e:.1f} mm")

    def _write_mode(self, mode):
        """Put the file back to center after a run, so the next edit to "circle" starts a new one."""
        try:
            data = json.loads(self.path.read_text())
            data["mode"] = mode
            self.path.write_text(json.dumps(data, indent=2) + "\n")
            self._mtime = self.path.stat().st_mtime
        except (OSError, ValueError) as e:
            self.log(f"[TRAJ] could not set mode {mode} in {self.path}: {e}")
