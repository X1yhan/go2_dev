"""Red ball segmentation shared by the detector and calibration overlay."""

import cv2


def detect_ball(bgr, min_area):
    """Return ((left, top, width, height), contour area) or None."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 110, 60), (10, 255, 255)) | \
        cv2.inRange(hsv, (170, 110, 60), (180, 255, 255))
    mask = cv2.morphologyEx(
        mask, cv2.MORPH_OPEN,
        cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(contour)
    if area < min_area:
        return None
    return cv2.boundingRect(contour), area
