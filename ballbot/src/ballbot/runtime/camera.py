import math
import time
import cv2
from picamera2 import Picamera2, Preview
from libcamera import Transform
import numpy as np
from collections import deque
import threading

from .plate import PlateTracker

def _load_camera_geometry():
    """config/camera.json: mm_per_px (frame scale on the plate) and plate_center_px (setpoint), both in the
    frame take_picture() returns. Measure again whenever the camera, its lens or its mount changes."""
    import json
    from pathlib import Path
    p = Path(__file__).resolve().parents[3] / "config" / "camera.json"
    try:
        text = p.read_text().strip()
    except FileNotFoundError:
        text = ""
    return json.loads(text) if text else {}


def _load_camera_map():
    import json
    from pathlib import Path
    p = Path(__file__).resolve().parents[3] / "config" / "camera_map.json"
    try:
        return json.loads(p.read_text())
    except FileNotFoundError:
        return {}


def _circle_3pt(x1, y1, x2, y2, x3, y3):
    d = 2 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
    if abs(d) < 1e-6:
        return None
    s1, s2, s3 = x1 * x1 + y1 * y1, x2 * x2 + y2 * y2, x3 * x3 + y3 * y3
    ux = (s1 * (y2 - y3) + s2 * (y3 - y1) + s3 * (y1 - y2)) / d
    uy = (s1 * (x3 - x2) + s2 * (x1 - x3) + s3 * (x2 - x1)) / d
    return ux, uy, math.hypot(x1 - ux, y1 - uy)


def _circle_lsq(x, y):
    """Algebraic (Kasa) least-squares circle fit."""
    A = np.column_stack([x, y, np.ones_like(x)])
    b = x * x + y * y
    (a, bb, c), *_ = np.linalg.lstsq(A, b, rcond=None)
    cx, cy = a / 2, bb / 2
    return cx, cy, math.sqrt(max(c + cx * cx + cy * cy, 0.0))


class Camera:
    #1640, 1232
    def __init__(self, resolution=(1640, 1232), format="RGB888", detector="shape"):
        self.picam2 = Picamera2()
        model = self.picam2.camera_properties.get("Model", "")
        # The camera looks up through the plate, so its image can be a mirror of the top view the
        # kinematics assume. config/camera_map.json {"hflip": bool, "vflip": bool} flips it at the sensor.
        self.cam_map = _load_camera_map()
        transform = Transform(hflip=int(self.cam_map.get("hflip", False)), vflip=int(self.cam_map.get("vflip", False)))
        # Every Camera Module 3 variant: libcamera names them imx708, imx708_wide, imx708_noir and
        # imx708_wide_noir. An exact match sent the Wide module down the generic branch below (4:3 output
        # that crops the 16:9 sensor, and a 2 MP frame whose resize alone cost ~21 ms per loop).
        if model.startswith("imx708"):
            # Camera Module 3: its 120 fps mode is a 1536x864 centre crop that cuts off the plate, so use the
            # full field of view mode (2304x1296, up to 56 fps) instead of forcing 120 fps.
            # Ask for a 16:9 output too: a 4:3 output from this 16:9 mode crops 12.5 % off each side.
            # The ISP scales to 768x432, so take_picture() only resizes a small frame down to 267x150.
            config = self.picam2.create_preview_configuration(main={"size": (768, 432), "format": format},
                                                              sensor={"output_size": (2304, 1296)},
                                                              transform=transform)
        else:
            config = self.picam2.create_preview_configuration(main={"size": resolution, "format": format}, controls={"FrameDurationLimits": (8333, 8333)},
                                                              transform=transform)
        self.picam2.configure(config)

        # "shape": round outline only (edges + RANSAC circle fit); "hough": plain HoughCircles;
        # "dark": the original black-ball mask
        if detector not in ("shape", "hough", "dark"):
            raise ValueError(f"unknown detector {detector!r}")
        self.detector = detector
        self.debug = False
        self.debug_mask = False
        # Hough parameters, in the 200 px wide frame take_picture() returns
        self.hough_min_r = 6
        self.hough_max_r = 45
        self.hough_param1 = 60   # Canny high threshold
        self.hough_param2 = 18   # accumulator votes needed: lower finds fainter circles, and more false ones
        # Ball gating (see _pick_ball), in 200 px frame units
        # take_picture() frames are 150 px tall (200x150 on a 4:3 camera, 267x150 on Camera Module 3),
        # so pixel scale, PID gains and the y setpoint stay those of the original 200x150 frame.
        self.frame_h = 150
        aspect = config["main"]["size"][0] / config["main"]["size"][1]
        self.frame_w = int(round(self.frame_h * aspect))
        geo = _load_camera_geometry()
        # Scale of the frame on the plate. Every size and speed below is set in mm and converted with it,
        # so a new camera or lens only needs config/camera.json measured again.
        self.mm_per_px = float(geo.get("mm_per_px", 0.394))
        px = lambda mm: mm / self.mm_per_px
        # Setpoint = plate centre, which need not be the frame centre
        c = geo.get("plate_center_px", (self.frame_w // 2, self.frame_h // 2))
        self.center = (int(round(c[0])), int(round(c[1])))
        self.roi_center = self.center
        # Plate = inside the ring's inner edge. The wide camera also sees the ring, its clamps and the
        # light behind them, whose arcs pass as circles; a detection must lie wholly inside the plate.
        self.plate_radius_mm = float(geo.get("plate_radius_mm", 1e6))
        self.roi_radius = px(self.plate_radius_mm)
        # Image angle (atan2 in image x right, y down) of the kinematics' +x axis = servo s2 (channel 15)
        self.rotation_deg = float(geo.get("rotation_deg", 180.0))
        # The ring's inner edge, tracked every frame (see plate.py): where the plate really is in the image
        self.plate = PlateTracker(self.center, self.roi_radius) if "plate_radius_mm" in geo else None
        self.max_jump_px = px(13.8)      # per frame at ~50 Hz
        self.track_timeout_s = 0.3
        self._last_valid_t = 0.0
        self._radii = deque(maxlen=60)
        # "shape" detector parameters (150 px tall frame)
        self.ball_min_r = int(round(px(4.7)))    # ball radius limits, 4.7-29.6 mm
        self.ball_max_r = int(round(px(29.6)))
        self.canny_lo, self.canny_hi = 30, 80
        self.alt_circularity = 0.7       # HOUGH_GRADIENT_ALT param2: 1.0 = perfect circle
        self.hough_methods = ("alt", "grad")  # "alt" = HOUGH_GRADIENT_ALT, "grad" = HOUGH_GRADIENT
        self.max_candidates = 3
        self.ransac_iters = 24
        self.min_support = 0.6           # share of the visible circumference that must be edge
        # Tracking: the ball rolls with inertia, so predict it with a constant-velocity Kalman filter
        self.search_margin_px = px(7.9)  # search window = 1.5 r + margin around the prediction
        self.gate_px = px(7.1)           # accept detections this close to the prediction
        self.kf_accel_std = px(1182.0)   # 1.2 m/s^2 (rolling ball at ~10 deg tilt), in px/s^2
        self.kf_meas_std = 1.5           # px
        self._kf_s = None
        self._kf_P = None
        self._kf_t = 0.0
        self._kf_last_meas = 0.0
        self._dbg_window = None
        self.acquire_support = 0.7       # stricter arc support to start a new track
        self.confirm_frames = 3          # consistent detections before the track is reported
        self._confirm = 0
        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4))
        self._rng = np.random.default_rng(0)
        self._dbg_edges = None
        self._dbg_candidates = []

        self.lower_black = np.array([0, 0, 0])
        self.upper_black = np.array([179, 255, 50])
        self.gray_threshold = 60

        self.queue = deque(maxlen=16)
        self.queue.append(self.center)
        
        self._last_debug_time = 0.0
        self.fps = 0.0
        self._fps_n, self._fps_t0 = 0, time.perf_counter()

        self.picam2.start()
        if "AfMode" in self.picam2.camera_controls:
            # Camera Module 3 has autofocus (V2 is fixed focus). Focus once on the plate and keep that lens
            # position, so focus does not hunt while the ball moves.
            if not self.picam2.autofocus_cycle():
                print("[CAM] autofocus did not converge; image may be soft", flush=True)

    def take_picture(self):
        image = self.picam2.capture_array()          # blocks until the next new frame
        now = time.perf_counter()
        self._fps_n += 1
        if now - self._fps_t0 >= 2.0:                 # frames actually delivered per second
            self.fps = self._fps_n / (now - self._fps_t0)
            self._fps_n, self._fps_t0 = 0, now
        return cv2.resize(image, (self.frame_w, self.frame_h), interpolation=cv2.INTER_AREA)

    def display(self, image, window_name="Camera Output"):
        cv2.imshow(window_name, image)
        cv2.waitKey(1) 

    def display_draw(self, image, center, window_name="Tracked Output"):
        x, y = center
        cv2.line(image, (x - 10, y), (x + 10, y), (0, 0, 255), 2)
        cv2.line(image, (x, y - 10), (x, y + 10), (0, 0, 255), 2)

    def terminate(self):
        self.picam2.stop()
        self.picam2.close()
        cv2.destroyAllWindows()

    def coordinate(self, image):
        if self.plate is not None:
            self.plate.update(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
        if self.detector == "shape":
            return self.coordinate_shape(image)
        if self.detector == "hough":
            return self.coordinate_hough(image)
        return self.coordinate_dark(image)

    # ------------------------------------------------------------------
    # "shape": find the ball by its round outline only (no colour), and track it as a body with inertia.
    #   1. predict where the ball is now from a constant-velocity Kalman filter (the ball rolls, it
    #      cannot teleport), and search only a window around that prediction; search the whole frame
    #      only when the ball has been lost for longer than track_timeout_s
    #   2. grey + CLAHE (local contrast: a pale ball on a pale ceiling still has an edge) + blur, Canny
    #   3. circle candidates from HoughCircles (hough_methods)
    #   4. each candidate: RANSAC circle fit on the Canny points near it, scored by arc support = share
    #      of the visible circumference that lies on an edge (a ball cut by the frame edge still counts;
    #      straight wall corners and specks don't)
    #   5. while tracking, accept only candidates within gate_px of the prediction and of the ball's
    #      usual size; the Kalman update then gives a smoothed position and a velocity estimate
    # ------------------------------------------------------------------
    def coordinate_shape(self, image):
        now = time.perf_counter()
        h, w = image.shape[:2]
        pred = self._kf_predict(now)
        x0, y0, x1, y1 = 0, 0, w, h
        if pred is not None:
            half = int(1.5 * self._r_est() + self.search_margin_px)
            px, py = int(pred[0]), int(pred[1])
            x0, y0 = max(0, px - half), max(0, py - half)
            x1, y1 = min(w, px + half), min(h, py + half)
            if x1 - x0 < 2 * self.ball_min_r or y1 - y0 < 2 * self.ball_min_r:
                x0, y0, x1, y1 = 0, 0, w, h
        self._dbg_window = (x0, y0, x1, y1)
        scored = self._detect_circles(image[y0:y1, x0:x1], (w, h), (x0, y0))
        self._dbg_candidates = scored

        best = None
        r_med = float(np.median(self._radii)) if len(self._radii) >= 10 else None
        for support, cx, cy, r in scored:                      # best support first
            if r_med is not None and not (0.6 * r_med <= r <= 1.6 * r_med):
                continue
            if math.hypot(cx - self.roi_center[0], cy - self.roi_center[1]) + r > self.roi_radius + 2:
                continue                                       # not wholly on the plate
            if pred is not None:
                if math.hypot(cx - pred[0], cy - pred[1]) > self.gate_px:
                    continue
            else:
                # starting a new track needs a whole ball in view, not a fragment at the edge
                if not (r <= cx < w - r and r <= cy < h - r) or support < self.acquire_support:
                    continue
            best = (cx, cy, r)
            break

        if best is None:
            if pred is None:
                self._confirm = 0
            return self._report(None, "shape")
        self._kf_update(best[0], best[1], now)
        # a real ball is seen again and again where the filter expects it; a flicker is not.
        # Report the track only after confirm_frames consistent detections.
        self._confirm = self._confirm + 1 if pred is not None else 1
        if self._confirm < self.confirm_frames:
            return self._report(None, "shape")
        fx = min(max(float(self._kf_s[0]), 0.0), w - 1.0)
        fy = min(max(float(self._kf_s[1]), 0.0), h - 1.0)
        return self._report((fx, fy, best[2]), "shape")

    def _detect_circles(self, img, frame_wh, offset):
        """Circles in img (a window of the frame), as (support, x, y, r) in frame coordinates, best first."""
        ox, oy = offset
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)             # picamera2 "RGB888" is BGR in memory
        gray = self._clahe.apply(gray)
        blur = cv2.GaussianBlur(gray, (5, 5), 1.2)
        edges = cv2.Canny(blur, self.canny_lo, self.canny_hi)
        if ox == 0 and oy == 0 and img.shape[1] == frame_wh[0] and img.shape[0] == frame_wh[1]:
            self._dbg_edges = edges
        else:
            full = np.zeros((frame_wh[1], frame_wh[0]), np.uint8)
            full[oy:oy + edges.shape[0], ox:ox + edges.shape[1]] = edges
            self._dbg_edges = full
        near = cv2.dilate(edges, np.ones((3, 3), np.uint8))
        ys, xs = np.nonzero(edges)
        max_r = min(self.ball_max_r, max(img.shape[:2]))

        cands = []
        for m in self.hough_methods:
            if m == "alt":
                c = cv2.HoughCircles(blur, cv2.HOUGH_GRADIENT_ALT, dp=1.5, minDist=10, param1=3 * self.canny_hi,
                                     param2=self.alt_circularity, minRadius=self.ball_min_r, maxRadius=max_r)
            else:
                c = cv2.HoughCircles(blur, cv2.HOUGH_GRADIENT, dp=1.5, minDist=10, param1=self.canny_hi,
                                     param2=self.hough_param2, minRadius=self.ball_min_r, maxRadius=max_r)
            if c is not None:
                cands.extend(tuple(map(float, v)) for v in c[0][: self.max_candidates])

        scored = []
        for cx, cy, r in cands:
            fit = self._ransac_circle(xs, ys, cx, cy, r)
            if fit is None:
                continue
            fx, fy, fr = fit
            if not (self.ball_min_r <= fr <= self.ball_max_r):
                continue
            # support is measured on the window, visibility on the whole frame
            support, _ = self._arc_support(near, fx, fy, fr, edges.shape[1], edges.shape[0])
            t = np.linspace(0, 2 * np.pi, 72, endpoint=False)
            vx, vy = fx + ox + fr * np.cos(t), fy + oy + fr * np.sin(t)
            visible = float(((vx >= 0) & (vx < frame_wh[0]) & (vy >= 0) & (vy < frame_wh[1])).mean())
            if visible >= 0.3 and support >= self.min_support:
                scored.append((support, fx + ox, fy + oy, fr))
        scored.sort(reverse=True)
        return scored

    def _ransac_circle(self, xs, ys, cx, cy, r, tol=1.5):
        """RANSAC circle on the edge points near a candidate (all hypotheses at once, vectorised)."""
        d = np.hypot(xs - cx, ys - cy)
        sel = np.abs(d - r) < 0.3 * r + 2
        px, py = xs[sel].astype(np.float64), ys[sel].astype(np.float64)
        n = len(px)
        if n < 12:
            return None
        idx = self._rng.integers(0, n, size=(self.ransac_iters, 3))
        x1, y1, x2, y2, x3, y3 = px[idx[:, 0]], py[idx[:, 0]], px[idx[:, 1]], py[idx[:, 1]], px[idx[:, 2]], py[idx[:, 2]]
        dd = 2 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
        ok = np.abs(dd) > 1e-6
        if not ok.any():
            return None
        x1, y1, x2, y2, x3, y3, dd = x1[ok], y1[ok], x2[ok], y2[ok], x3[ok], y3[ok], dd[ok]
        s1, s2, s3 = x1 * x1 + y1 * y1, x2 * x2 + y2 * y2, x3 * x3 + y3 * y3
        ux = (s1 * (y2 - y3) + s2 * (y3 - y1) + s3 * (y1 - y2)) / dd
        uy = (s1 * (x3 - x2) + s2 * (x1 - x3) + s3 * (x2 - x1)) / dd
        ur = np.hypot(x1 - ux, y1 - uy)
        res = np.abs(np.hypot(px[None, :] - ux[:, None], py[None, :] - uy[:, None]) - ur[:, None]) < tol
        counts = res.sum(axis=1)
        k = int(np.argmax(counts))
        if counts[k] < 12:
            return None
        inl = res[k]
        return _circle_lsq(px[inl], py[inl])

    # --- constant-velocity Kalman filter on the ball centre (state x, y, vx, vy; px and px/s) ---
    def _kf_predict(self, now):
        if self._kf_s is None or now - self._kf_last_meas > self.track_timeout_s:
            self._kf_s = None
            return None
        dt = max(1e-3, now - self._kf_t)
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = self.kf_accel_std ** 2
        G = np.array([[0.5 * dt * dt, 0], [0, 0.5 * dt * dt], [dt, 0], [0, dt]])
        self._kf_s = F @ self._kf_s
        self._kf_P = F @ self._kf_P @ F.T + G @ G.T * q
        self._kf_t = now
        return float(self._kf_s[0]), float(self._kf_s[1])

    def _kf_update(self, zx, zy, now):
        if self._kf_s is None:
            self._kf_s = np.array([zx, zy, 0.0, 0.0])
            self._kf_P = np.diag([4.0, 4.0, 1e4, 1e4])
        else:
            H = np.array([[1.0, 0, 0, 0], [0, 1.0, 0, 0]])
            R = np.eye(2) * self.kf_meas_std ** 2
            y = np.array([zx, zy]) - H @ self._kf_s
            S = H @ self._kf_P @ H.T + R
            K = self._kf_P @ H.T @ np.linalg.inv(S)
            self._kf_s = self._kf_s + K @ y
            self._kf_P = (np.eye(4) - K @ H) @ self._kf_P
        self._kf_t = now
        self._kf_last_meas = now

    @property
    def ball_velocity(self):
        """Estimated ball velocity in px/s (vx, vy), or (0, 0) when not tracking."""
        if self._kf_s is None:
            return 0.0, 0.0
        return float(self._kf_s[2]), float(self._kf_s[3])

    def _r_est(self):
        return float(np.median(self._radii)) if self._radii else 0.5 * self.ball_max_r

    @staticmethod
    def _arc_support(near, cx, cy, r, w, h, n=72):
        t = np.linspace(0, 2 * np.pi, n, endpoint=False)
        x = np.round(cx + r * np.cos(t)).astype(int)
        y = np.round(cy + r * np.sin(t)).astype(int)
        inside = (x >= 0) & (x < w) & (y >= 0) & (y < h)
        visible = inside.mean()
        if inside.sum() == 0:
            return 0.0, 0.0
        hits = near[y[inside], x[inside]] > 0
        return float(hits.mean()), float(visible)

    def _report(self, best, name):
        if best is not None:
            cx, cy, r = best
            self.last_radius = float(r)
            self._radii.append(float(r))
            self._last_valid_t = time.time()
            center = (int(round(cx)), int(round(cy)))
            self.queue.append(center)
            return center[0], center[1], True
        now = time.time()
        if self.debug and now - self._last_debug_time > 0.5:
            print(f"{now:.3f}  NO DETECTION  ({name})")
            self._last_debug_time = now
        last_center = self.queue[-1]
        self.queue.append(last_center)
        return last_center[0], last_center[1], False

    def coordinate_hough(self, image):
        gray = cv2.medianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), 3)   # picamera2 "RGB888" is BGR in memory
        if getattr(self, "debug_mask", False):
            self._dbg_mask = cv2.Canny(gray, self.hough_param1 // 2, self.hough_param1)
            self._dbg_gray = gray
        circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, dp=1, minDist=8,
                                   param1=self.hough_param1, param2=self.hough_param2,
                                   minRadius=self.hough_min_r, maxRadius=self.hough_max_r)
        cands = [] if circles is None else [tuple(c) for c in circles[0]]
        return self._report(self._pick_ball(cands, image.shape), "hough")

    def _pick_ball(self, circles, shape):
        """Choose the ball among candidates (best first), rejecting what the ball can't be.

        The camera looks up through the clear plate, so the frame also holds ceiling lights, LEDs and
        wall corners. Reject centres outside the frame or plate area, wrong sizes, and jumps away from
        where the ball was a moment ago.
        """
        h, w = shape[:2]
        sx, sy = self.roi_center
        now = time.time()
        tracking = now - self._last_valid_t < self.track_timeout_s
        lx, ly = self.queue[-1]
        r_med = float(np.median(self._radii)) if len(self._radii) >= 10 else None
        best, best_d = None, None
        for cx, cy, r in circles:
            if not (0 <= cx < w and 0 <= cy < h):                      # centre must be in view
                continue
            if math.hypot(cx - sx, cy - sy) > self.roi_radius:         # off the plate
                continue
            if r_med is not None and not (0.6 * r_med <= r <= 1.6 * r_med):
                continue
            d = math.hypot(cx - lx, cy - ly)
            if tracking:
                if d > self.max_jump_px:                               # the ball can't teleport
                    continue
                if best is None or d < best_d:
                    best, best_d = (cx, cy, r), d
            else:
                return cx, cy, r                                       # not tracking: best valid
        return best

    def coordinate_dark(self, image):
        frame_blurred = cv2.GaussianBlur(image, (3, 3), 0)

        frame_hsv = cv2.cvtColor(frame_blurred, cv2.COLOR_RGB2HSV)
        frame_gray = cv2.cvtColor(frame_blurred, cv2.COLOR_RGB2GRAY)

        mask_hsv = cv2.inRange(frame_hsv, self.lower_black, self.upper_black)
        mask_gray = cv2.threshold(frame_gray, self.gray_threshold, 255, cv2.THRESH_BINARY_INV)[1]
        mask_combined = cv2.bitwise_or(mask_hsv, mask_gray)

        mask_eroded = cv2.erode(mask_combined, None, iterations=1)
        mask_dilated = cv2.dilate(mask_eroded, None, iterations=1)
        
        if getattr(self, "debug_mask", False):
            # store for main thread to display
            self._dbg_mask = mask_dilated
            self._dbg_gray = frame_gray

        
        valid_detections = []
        contours, _ = cv2.findContours(mask_dilated.copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best_dbg = None

        for contour in contours:
            (cx, cy), radius = cv2.minEnclosingCircle(contour)
            radius = int(radius)
            if radius < 5 or radius > 100:
                continue

            area = cv2.contourArea(contour)
            perimeter = cv2.arcLength(contour, True)
            if perimeter == 0:
                continue

            circularity = (4 * np.pi * area) / (perimeter ** 2)
            if circularity < 0.6:
                continue
            
            if best_dbg is None or area > best_dbg[0]:
                best_dbg = (area, radius, circularity)

            x, y, w, h = cv2.boundingRect(contour)
            valid_detections.append((area, (int(x + w / 2), int(y + h / 2))))

        if valid_detections:
            best_center = max(valid_detections, key=lambda item: item[0])[1]
            self.queue.append(best_center)
            return best_center[0], best_center[1], True
        else:
            now = time.time()
            last = getattr(self, "_last_debug_time", 0.0)
            if self.debug and now - last > 0.5:
                print(f"{now:.3f}  NO DETECTION  contours={len(contours)}")
                self._last_debug_time = now

        # Keep queue stable for drawing, but report invalid to control
        last_center = self.queue[-1]
        self.queue.append(last_center)
        return last_center[0], last_center[1], False



if __name__ == "__main__":
    cam = Camera()
    cam.debug = False           # prints
    cam.debug_mask = False      # show mask windows

    
    try:
        while True:
            img = cam.take_picture()
            x, y, valid = cam.coordinate(img)

            cam.display_draw(img, (x, y))

            if time.time() - getattr(cam, "_tprint", 0) > 0.5:
                print("center:", (x, y), "valid:", valid)
                cam._tprint = time.time()

            # Exit if 'q' is pressed
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    finally:
        cam.terminate()

