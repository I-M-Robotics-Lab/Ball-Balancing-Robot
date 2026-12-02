import time
import cv2
from picamera2 import Picamera2, Preview
import numpy as np
from collections import deque
import threading

class Camera:
    #1640, 1232
    def __init__(self, resolution=(1640, 1232), format="RGB888", detector="hough"):
        self.picam2 = Picamera2()
        model = self.picam2.camera_properties.get("Model", "")
        if model == "imx708":
            # Camera Module 3: its 120 fps mode is a 1536x864 centre crop that cuts off the plate, so use the
            # full field of view mode (2304x1296, up to 56 fps) instead of forcing 120 fps.
            config = self.picam2.create_preview_configuration(main={"size": resolution, "format": format},
                                                              sensor={"output_size": (2304, 1296)})
        else:
            config = self.picam2.create_preview_configuration(main={"size": resolution, "format": format}, controls={"FrameDurationLimits": (8333, 8333)})
        self.picam2.configure(config)

        # "hough" finds the ball by its round outline (any colour); "dark" is the original black-ball mask
        if detector not in ("hough", "dark"):
            raise ValueError(f"unknown detector {detector!r}")
        self.detector = detector
        self.debug = False
        self.debug_mask = False
        # Hough parameters, in the 200 px wide frame take_picture() returns
        self.hough_min_r = 6
        self.hough_max_r = 45
        self.hough_param1 = 60   # Canny high threshold
        self.hough_param2 = 18   # accumulator votes needed: lower finds fainter circles, and more false ones

        self.lower_black = np.array([0, 0, 0])
        self.upper_black = np.array([179, 255, 50])
        self.gray_threshold = 60

        self.queue = deque(maxlen=16)
        self.queue.append((100, 75))  
        
        self._last_debug_time = 0.0

        self.picam2.start()
        if "AfMode" in self.picam2.camera_controls:
            # Camera Module 3 has autofocus (V2 is fixed focus). Focus once on the plate and keep that lens
            # position, so focus does not hunt while the ball moves.
            if not self.picam2.autofocus_cycle():
                print("[CAM] autofocus did not converge; image may be soft", flush=True)

    def take_picture(self):
        image = self.picam2.capture_array()
        scale = 200.0 / image.shape[1]
        frame_resized = cv2.resize(image, (200, int(image.shape[0] * scale)))
        return frame_resized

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
        if self.detector == "hough":
            return self.coordinate_hough(image)
        return self.coordinate_dark(image)

    def coordinate_hough(self, image):
        gray = cv2.medianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), 3)   # picamera2 "RGB888" is BGR in memory
        if getattr(self, "debug_mask", False):
            self._dbg_mask = cv2.Canny(gray, self.hough_param1 // 2, self.hough_param1)
            self._dbg_gray = gray
        circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, dp=1, minDist=image.shape[1],
                                   param1=self.hough_param1, param2=self.hough_param2,
                                   minRadius=self.hough_min_r, maxRadius=self.hough_max_r)
        if circles is not None:
            cx, cy, r = circles[0][0]           # strongest circle
            self.last_radius = float(r)
            center = (int(round(cx)), int(round(cy)))
            self.queue.append(center)
            return center[0], center[1], True
        now = time.time()
        if self.debug and now - self._last_debug_time > 0.5:
            print(f"{now:.3f}  NO DETECTION  (hough)")
            self._last_debug_time = now
        last_center = self.queue[-1]
        self.queue.append(last_center)
        return last_center[0], last_center[1], False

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

