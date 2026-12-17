import csv
import os
import numpy as np
from datetime import datetime


class Enregistrement:

    def __init__(self):

        os.makedirs(
            "experiences",
            exist_ok=True
        )

        date = datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )

        self.path = (
            f"experiences/mesures_{date}.csv"
        )

        self.fichier = open(
            self.path,
            "w",
            newline=""
        )

        self.writer = csv.writer(
            self.fichier
        )

        colonnes = [
            "temps",
            "dt",
            "X_brut",
            "Y_brut",
            "Vx_brut",
            "Vy_brut",
            "V_brut",
            "X_filtre",
            "Y_filtre",
            "Vx_filtre",
            "Vy_filtre",
            "V_filtre",
            "sigma_X",
            "sigma_Y",
            "sigma_Vx",
            "sigma_Vy",
            "detected",
            "valid",
            "fps"
        ]

        for i in range(4):

            for j in range(4):

                colonnes.append(
                    f"P{i}{j}"
                )

        self.writer.writerow(colonnes)

    def ajouter(self, temps, dt,
                mesure, vitesse_brute,
                etat, P, fps):

        nan = float("nan")

        detected = int(mesure is not None)

        valid = int(etat is not None)

        if mesure is None:

            mesure = (nan, nan)

        if etat is None:

            etat = (nan, nan, nan, nan)

        if P is None:

            P = np.full((4, 4), nan)

        X, Y = mesure

        Vxb, Vyb = vitesse_brute

        Xf, Yf, Vx, Vy = etat

        sigmas = np.sqrt(
            np.maximum(np.diag(P), 0)
        )

        ligne = [
            temps,
            dt,
            X,
            Y,
            Vxb,
            Vyb,
            np.hypot(Vxb, Vyb),
            Xf,
            Yf,
            Vx,
            Vy,
            np.hypot(Vx, Vy),
            *sigmas,
            detected,
            valid,
            fps
        ]

        ligne.extend(
            P.flatten().tolist()
        )

        self.writer.writerow(ligne)

    def fermer(self):

        self.fichier.close()

        print("CSV sauvegarde :", self.path)