import cv2
import numpy as np
import config as cfg


class Homographie:

    def __init__(self):

        self.points = []
        self.H = None

    def select_point(self, event, x, y,
                     flags, param):

        if event == cv2.EVENT_LBUTTONDOWN:

            if len(self.points) < 4:
                self.points.append([x, y])

    def calibrer(self, camera):

        instructions = [
            "Coin haut gauche",
            "Coin haut droite",
            "Coin bas droite",
            "Coin bas gauche"
        ]

        cv2.namedWindow("Calibration")

        cv2.setMouseCallback(
            "Calibration",
            self.select_point
        )

        while True:

            image = camera.lire()

            if image is None:
                return False

            for i, point in enumerate(self.points):

                p = tuple(point)

                cv2.circle(
                    image, p, 5,
                    (0, 0, 255), -1
                )

                cv2.putText(
                    image,
                    str(i+1),
                    (p[0]+8, p[1]-8),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 0, 255),
                    2
                )

            if len(self.points) >= 2:

                cv2.polylines(
                    image,
                    [np.array(
                        self.points,
                        dtype=np.int32
                    )],
                    len(self.points) == 4,
                    (255, 255, 0),
                    2
                )

            if len(self.points) < 4:

                message = instructions[
                    len(self.points)
                ]

            else:

                message = "Entree : valider | R : refaire"

            cv2.putText(
                image,
                message,
                (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (255, 255, 255),
                2
            )

            cv2.imshow("Calibration", image)

            key = cv2.waitKey(1) & 0xFF

            if key == ord("r"):

                self.points.clear()

            elif key == ord("q"):

                cv2.destroyWindow("Calibration")
                return False

            elif key in (13, 10):

                if len(self.points) == 4:

                    polygon = np.array(
                        self.points,
                        dtype=np.int32
                    )

                    if (
                        cv2.isContourConvex(polygon)
                        and cv2.contourArea(polygon) > 100
                    ):

                        break

                    self.points.clear()

        source = np.array(
            self.points,
            dtype=np.float32
        )

        destination = np.array([
            [0, 0],
            [cfg.WIDTH-1, 0],
            [cfg.WIDTH-1, cfg.HEIGHT-1],
            [0, cfg.HEIGHT-1]
        ], dtype=np.float32)

        self.H = cv2.getPerspectiveTransform(
            source,
            destination
        )

        cv2.destroyWindow("Calibration")

        return True

    def transformer(self, image):

        return cv2.warpPerspective(
            image,
            self.H,
            (cfg.WIDTH, cfg.HEIGHT),
            flags=cv2.INTER_LINEAR
        )