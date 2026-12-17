import cv2
import numpy as np
import os
import config as cfg


class KalmanBille:

    def __init__(self):

        self.kf = cv2.KalmanFilter(4, 2)

        self.kf.measurementMatrix = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0]
        ], dtype=np.float32)

        if os.path.exists("R_mesuree.npy"):

            R = np.load("R_mesuree.npy")

        else:

            R = (
                np.eye(2)
                * cfg.SIGMA_MESURE**2
            )

        self.kf.measurementNoiseCov = (
            R.astype(np.float32)
        )

        P0 = np.zeros((4, 4), dtype=np.float32)

        P0[:2, :2] = R

        P0[2:, 2:] = (
            np.eye(2)
            * cfg.SIGMA_VITESSE_INITIALE**2
        )

        self.kf.errorCovPost = P0

        self.initialise = False

    def update(self, mesure, dt):

        if not self.initialise:

            if mesure is None:
                return None

            X, Y = mesure

            self.kf.statePost = np.array([
                [X],
                [Y],
                [0],
                [0]
            ], dtype=np.float32)

            self.initialise = True

            return X, Y, 0.0, 0.0

        self.kf.transitionMatrix = np.array([
            [1, 0, dt, 0],
            [0, 1, 0, dt],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ], dtype=np.float32)

        G = np.array([
            [dt**2/2, 0],
            [0, dt**2/2],
            [dt, 0],
            [0, dt]
        ], dtype=np.float32)

        self.kf.processNoiseCov = (
            cfg.SIGMA_ACCELERATION**2
            * (G @ G.T)
        )

        prediction = self.kf.predict()

        if mesure is not None:

            z = np.array(
                mesure,
                dtype=np.float32
            ).reshape(2, 1)

            etat = self.kf.correct(z)

        else:

            etat = prediction

        return tuple(
            float(v) for v in etat.flatten()
        )

    def covariance(self):

        if not self.initialise:
            return None

        return self.kf.errorCovPost.copy()