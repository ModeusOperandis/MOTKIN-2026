
import cv2
import numpy as np
import config as cfg


def detecter(image):

    hsv = cv2.cvtColor(
        image,
        cv2.COLOR_BGR2HSV
    )

    mask = cv2.inRange(
        hsv,
        cfg.LOWER_GREEN,
        cfg.UPPER_GREEN
    )

    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_CLOSE,
        cfg.KERNEL
    )

    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    valid_contours = []

    for contour in contours:

        area = cv2.contourArea(contour)

        if area < cfg.MIN_AREA:
            continue

        perimeter = cv2.arcLength(
            contour, True
        )

        if perimeter == 0:
            continue

        circularity = (
            4 * np.pi * area / perimeter**2
        )

        if circularity >= cfg.MIN_CIRCULARITY:

            valid_contours.append(contour)

    if not valid_contours:

        return None, None, mask

    contour = max(
        valid_contours,
        key=cv2.contourArea
    )

    (x, y), radius = cv2.minEnclosingCircle(
        contour
    )

    return (x, y), contour, mask