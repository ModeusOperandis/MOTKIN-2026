
import cv2
import numpy as np


class KalmanBille:

    def __init__(self):

        # 4 variables d'etat : x, y, vx, vy
        # 2 mesures : x, y
        self.kf = cv2.KalmanFilter(4, 2)

        # Matrice d'observation H
        self.kf.measurementMatrix = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0]
        ], dtype=np.float32)

        # Matrice de bruit de mesure R
        self.kf.measurementNoiseCov = (
            np.eye(2, dtype=np.float32) * 4
        )

        # Matrice de covariance initiale P
        self.kf.errorCovPost = np.diag(
            [4, 4, 10000, 10000]
        ).astype(np.float32)

        # Incertitude sur l'acceleration
        self.sigma_a = 1000.0

        self.initialise = False

    def update(self, mesure, dt):

        # Initialisation a la premiere detection
        if not self.initialise:

            if mesure is None:
                return None

            x, y = mesure

            self.kf.statePost = np.array([
                [x],
                [y],
                [0],
                [0]
            ], dtype=np.float32)

            self.initialise = True

            return float(x), float(y), 0.0, 0.0

        # Matrice de transition A
        self.kf.transitionMatrix = np.array([
            [1, 0, dt, 0],
            [0, 1, 0, dt],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ], dtype=np.float32)

        # Calcul de la matrice Q
        G = np.array([
            [dt**2 / 2, 0],
            [0, dt**2 / 2],
            [dt, 0],
            [0, dt]
        ], dtype=np.float32)

        self.kf.processNoiseCov = (
            self.sigma_a**2 * (G @ G.T)
        )

        # Phase 1 : Prediction
        prediction = self.kf.predict()

        # Phase 2 : Correction
        if mesure is not None:

            x, y = mesure

            z = np.array([
                [x],
                [y]
            ], dtype=np.float32)

            etat = self.kf.correct(z)

        else:
            etat = prediction

        # Retour de la position et de la vitesse
        return (
            float(etat[0, 0]),
            float(etat[1, 0]),
            float(etat[2, 0]),
            float(etat[3, 0])
        )
