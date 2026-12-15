"""HSV colour goal detection with OpenCV.

The goal is a blue marker. Pixels inside the HSV range are kept, noise is
removed with morphological opening, and the largest blob gives the goal's
horizontal offset in the image (used to steer towards it) and its size
(used to decide that the robot has arrived).
"""
import cv2
import numpy as np

HSV_LOWER = np.array([90, 80, 80])
HSV_UPPER = np.array([130, 255, 255])


def detect_goal(bgr, min_area=400, lower=HSV_LOWER, upper=HSV_UPPER):
    """Return None, or dict(offset=-1..1 from image centre, area_ratio=blob area / image area)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, lower, upper)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    blob = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(blob)
    if area < min_area:
        return None
    m = cv2.moments(blob)
    cx = m["m10"] / m["m00"]
    w = bgr.shape[1]
    return {"offset": (cx - w / 2) / (w / 2), "area_ratio": area / (bgr.shape[0] * w)}
