"""Browser live view of the runtime's ball detection. Does not arm or move the servos.

    python -m ballbot.tools.liveview          then open http://<pi>:8000

Shows the exact 200 px frame Camera.take_picture() gives the controller, enlarged, with the detected
centre, the radius (Hough) and the setpoint (100, 75). /stats returns detection rate and loop fps.
"""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

from ballbot.runtime.camera import Camera

SCALE = 4                    # 200 px frame shown at 800 px
SETPOINT = (100, 75)         # main.py's x_t, y_t

latest = None
stats = {"frames": 0, "detected": 0, "fps": 0.0}
lock = threading.Lock()


def loop(cam):
    global latest
    t0 = time.time()
    while True:
        frame = cam.take_picture()
        x, y, valid = cam.coordinate(frame)
        big = cv2.resize(frame, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_NEAREST)
        sx, sy = SETPOINT
        cv2.drawMarker(big, (sx * SCALE, sy * SCALE), (255, 255, 0), cv2.MARKER_TILTED_CROSS, 24, 2)
        color = (0, 255, 0) if valid else (0, 0, 255)   # BGR: the frame is BGR in memory
        if valid and cam.detector == "hough":
            cv2.circle(big, (x * SCALE, y * SCALE), int(cam.last_radius * SCALE), color, 3)
        cv2.drawMarker(big, (x * SCALE, y * SCALE), color, cv2.MARKER_CROSS, 30, 3)
        label = f"{cam.detector}  x={x} y={y}  {'OK' if valid else 'NO DETECTION (holding last)'}"
        cv2.putText(big, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
        ok, jpg = cv2.imencode(".jpg", big, [cv2.IMWRITE_JPEG_QUALITY, 80])
        with lock:
            latest = jpg.tobytes()
            stats["frames"] += 1
            stats["detected"] += int(valid)
            stats["fps"] = round(stats["frames"] / (time.time() - t0), 1)
            stats["last"] = {"x": x, "y": y, "valid": valid}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def _send(self, ctype, body):
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/frame.jpg":
            with lock:
                data = latest or b""
            self._send("image/jpeg", data)
        elif self.path == "/stats":
            with lock:
                body = json.dumps(stats).encode()
            self._send("application/json", body)
        elif self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
            self.end_headers()
            while True:
                with lock:
                    data = latest
                if data:
                    self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\n\r\n" + data + b"\r\n")
                time.sleep(0.05)
        else:
            self._send("text/html", b'<html><body style="margin:0;background:#111;text-align:center">'
                                    b'<img src="/stream" style="max-width:100vw;max-height:100vh"></body></html>')


def main():
    cam = Camera()
    threading.Thread(target=loop, args=(cam,), daemon=True).start()
    print("[liveview] http://0.0.0.0:8000", flush=True)
    ThreadingHTTPServer(("0.0.0.0", 8000), Handler).serve_forever()


if __name__ == "__main__":
    main()
