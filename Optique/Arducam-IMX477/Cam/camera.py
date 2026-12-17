import cv2
import numpy as np
import config as cfg


class Camera:

    def __init__(self):

        self.cap = cv2.VideoCapture(
            cfg.CAMERA_INDEX,
            cv2.CAP_DSHOW
        )

        self.cap.set(
            cv2.CAP_PROP_FOURCC,
            cv2.VideoWriter_fourcc(*"MJPG")
        )

        self.cap.set(
            cv2.CAP_PROP_FRAME_WIDTH,
            cfg.CAMERA_WIDTH
        )

        self.cap.set(
            cv2.CAP_PROP_FRAME_HEIGHT,
            cfg.CAMERA_HEIGHT
        )

        self.cap.set(
            cv2.CAP_PROP_FPS,
            cfg.CAMERA_FPS
        )

        if not self.cap.isOpened():
            raise RuntimeError("Erreur camera")

        ret, frame = self.cap.read()

        if not ret:
            self.cap.release()
            raise RuntimeError("Erreur acquisition")

        h, w = frame.shape[:2]

        camera_matrix = np.array([
            [w, 0, w/2],
            [0, w, h/2],
            [0, 0, 1]
        ], dtype=np.float64)

        dist_coeffs = np.array([
            -0.2, -0.17, 0, 0, 0.48
        ], dtype=np.float64)

        self.map1, self.map2 = (
            cv2.initUndistortRectifyMap(
                camera_matrix,
                dist_coeffs,
                None,
                camera_matrix,
                (w, h),
                cv2.CV_16SC2
            )
        )

    def lire(self):

        ret, frame = self.cap.read()

        if not ret:
            return None

        image = cv2.remap(
            frame,
            self.map1,
            self.map2,
            cv2.INTER_LINEAR
        )

        return cv2.flip(image, -1)

    def fermer(self):

        self.cap.release()