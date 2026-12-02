"""Open-loop sense check before closing the loop: tilt the plate, watch where the ball rolls.

    BALLBOT_HW=1 PYTHONPATH=src python -m ballbot.tools.tiltcheck

For each test direction phi, waits until the ball sits still near the setpoint (place it there by hand),
tilts the plate by THETA degrees toward phi for up to TILT_S seconds, then levels the plate again.

PID.pid() uses err = ball - setpoint and commands tilt direction phi = atan2(err_y, err_x), so a tilt at
phi must push the ball back the other way: in image coordinates the ball has to roll toward phi + 180.
"""
import math
import time

from ballbot.runtime.camera import Camera
from ballbot.runtime.controller import RobotController
from ballbot.runtime.robotKinematics import RobotKinematics

H = 8.26                  # main.py's plate height
THETA = 4.0               # deg
TILT_S = 0.6
MOVE_PX = 25              # stop the tilt once the ball has moved this far
NEAR_PX = 25
STILL_S = 1.0


def read(cam):
    return cam.coordinate(cam.take_picture())


def wait_centered(cam, timeout=90):
    print(f"  place the ball near the centre and let go ...", flush=True)
    t_end = time.time() + timeout
    still_since, last = None, None
    while time.time() < t_end:
        x, y, ok = read(cam)
        near = ok and math.hypot(x - cam.center[0], y - cam.center[1]) < NEAR_PX
        steady = last is not None and math.hypot(x - last[0], y - last[1]) < 2
        last = (x, y)
        if near and steady:
            still_since = still_since or time.time()
            if time.time() - still_since >= STILL_S:
                return x, y
        else:
            still_since = None
    raise TimeoutError("ball never sat still near the centre")


def tilt_once(cam, robot, phi):
    x0, y0 = wait_centered(cam)
    robot.Goto_N_time_spherical(THETA, phi, H)
    t_end = time.time() + TILT_S
    x, y = x0, y0
    while time.time() < t_end:
        x, y, ok = read(cam)
        if ok and math.hypot(x - x0, y - y0) >= MOVE_PX:
            break
    robot.Goto_N_time_spherical(0.0, 0.0, H)
    dx, dy = x - x0, y - y0
    if math.hypot(dx, dy) < 5:
        print(f"  phi={phi:>3}: ball barely moved ({dx:+.0f},{dy:+.0f}) px", flush=True)
        return None
    rolled = math.degrees(math.atan2(dy, dx)) % 360
    expected = (phi + 180) % 360
    off = (rolled - expected + 180) % 360 - 180
    print(f"  phi={phi:>3}: ball rolled ({dx:+.0f},{dy:+.0f}) px -> {rolled:5.1f} deg, "
          f"expected {expected:5.1f} deg, off by {off:+6.1f}", flush=True)
    return off


def main():
    cam = Camera()
    robot = RobotController(RobotKinematics())
    robot.arm()
    robot.Goto_N_time_spherical(0.0, 0.0, H)
    try:
        offs = []
        for phi in (0, 90, 180, 270):
            print(f"[tiltcheck] direction phi={phi}", flush=True)
            offs.append(tilt_once(cam, robot, phi))
        good = [o for o in offs if o is not None]
        print(f"[tiltcheck] offsets: {offs}", flush=True)
        if good and all(abs(o) < 45 for o in good):
            print("[tiltcheck] PASS: tilt directions match the controller's sign convention", flush=True)
        else:
            print("[tiltcheck] FAIL: servo order/direction does not match the camera frame", flush=True)
    finally:
        robot.disarm()


if __name__ == "__main__":
    main()
