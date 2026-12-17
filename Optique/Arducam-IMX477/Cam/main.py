import cv2
import numpy as np
import time
import multiprocessing as mp

import config as cfg

from camera import Camera
from homographie import Homographie
from detection import detecter
from repere import pixel_to_metre, metre_to_pixel, afficher_repere
from kalman_bille import KalmanBille
from visualisation import Visualisation
from enregistrement import Enregistrement
from communication import Communication


# ============================================================
# PROGRAMME PRINCIPAL
# ============================================================

def main():

    camera = None
    graphes = None
    csv_file = None
    udp = None

    try:

        # Initialisation des modules
        modules = initialiser_modules()

        if modules is None:
            return

        camera, homographie, csv_file, graphes, udp = modules

        etat = initialiser_etat()

        print("Observation en cours")

        if cfg.ENABLE_VISUALISATION:
            print("Q : arreter")

        while True:

            # Début du chronométrage de la boucle
            debut_boucle = time.perf_counter()

            # ------------------------------------------------
            # T1 - ACQUISITION ET TEMPS
            # ------------------------------------------------

            image, now, dt, temps = lire_image(camera, etat)

            if image is None:
                break

            # ------------------------------------------------
            # T2 - HOMOGRAPHIE
            # ------------------------------------------------

            image_h = homographie.transformer(image)

            # ------------------------------------------------
            # T3 - DETECTION
            # ------------------------------------------------

            centre, contour, mask = traiter_detection(image_h)

            # ------------------------------------------------
            # T4 - MESURES ET VITESSES BRUTES
            # ------------------------------------------------

            mesure, Vxb, Vyb = calculer_mesure_et_vitesses(
                centre, now, etat
            )

            # ------------------------------------------------
            # T5 - FILTRE DE KALMAN
            # ------------------------------------------------

            resultat, covariance = mettre_a_jour_kalman(
                mesure, now, dt, etat
            )

            # ------------------------------------------------
            # T6 - EXTRACTION DE L'ETAT ESTIME
            # ------------------------------------------------

            Xf, Yf, Vx, Vy = extraire_etat_filtre(resultat)

            # ------------------------------------------------
            # T7 - CALCUL FPS
            # ------------------------------------------------

            fps = (
                mettre_a_jour_fps(etat, now)
                if cfg.ENABLE_FPS else 0.0
            )

            # ------------------------------------------------
            # T8 - COMMUNICATION UDP
            # ------------------------------------------------

            if cfg.ENABLE_UDP:
                envoyer_donnees_udp(
                    udp, resultat, covariance, mesure
                )

            # ------------------------------------------------
            # T9 - GRAPHES
            # ------------------------------------------------

            if cfg.ENABLE_GRAPH:
                mettre_a_jour_graphes(
                    graphes, temps, Vxb, Vx, Vyb, Vy
                )

            # ------------------------------------------------
            # T10 - VISUALISATION : DESSIN ET AFFICHAGE
            # ------------------------------------------------

            arret_demande = False

            if cfg.ENABLE_VISUALISATION:

                dessiner_detection(image_h, contour, centre)

                dessiner_position_filtree(
                    image_h, resultat, Xf, Yf, mesure
                )

                afficher_repere(image_h)

                textes = construire_textes(
                    mesure, Vxb, Vyb,
                    resultat, covariance, fps
                )

                afficher_textes(image, textes)

                afficher_fenetres(image, image_h, mask)

                if cv2.waitKey(1) & 0xFF == ord("q"):
                    arret_demande = True

            # ------------------------------------------------
            # T11 - CHRONOMETRAGE DE LA BOUCLE
            # ------------------------------------------------

            temps_boucle_ms = (
                time.perf_counter() - debut_boucle
            ) * 1000

            # ------------------------------------------------
            # T12 - ENREGISTREMENT CSV
            # ------------------------------------------------

            if cfg.ENABLE_CSV:
                enregistrer_donnees(
                    csv_file,
                    temps,
                    dt,
                    temps_boucle_ms,
                    mesure,
                    Vxb,
                    Vyb,
                    resultat,
                    covariance,
                    fps
                )

            # ------------------------------------------------
            # T13 - AFFICHAGE DU TEMPS DE BOUCLE
            # ------------------------------------------------

            if cfg.ENABLE_TIMING:

                print(
                    f"\rTemps boucle : {temps_boucle_ms:.2f} ms | "
                    f"FPS : {fps:.1f}",
                    end="",
                    flush=True
                )

            if arret_demande:
                break

    except KeyboardInterrupt:
        print("\nArret demande")

    finally:
        fermer_modules(camera, graphes, csv_file, udp)


# ============================================================
# INITIALISATION
# ============================================================

def initialiser_modules():
    """Initialise la camera, l'homographie et les modules optionnels."""

    camera = Camera()
    homographie = Homographie()

    if not homographie.calibrer(camera):
        camera.fermer()
        return None

    csv_file = Enregistrement() if cfg.ENABLE_CSV else None

    graphes = Visualisation() if cfg.ENABLE_GRAPH else None

    udp = Communication() if cfg.ENABLE_UDP else None

    return camera, homographie, csv_file, graphes, udp


def initialiser_etat():
    """Initialise les variables de suivi, de temps et de FPS."""

    start = time.perf_counter()

    return {
        "kalman": KalmanBille(),

        "previous_measure": None,
        "previous_measure_time": None,

        "last_detection": None,

        "start": start,
        "previous_time": start,

        "fps_start": start,
        "fps_count": 0,
        "fps": 0.0
    }


# ============================================================
# T1 - ACQUISITION ET TEMPS
# ============================================================

def lire_image(camera, etat):
    """Lit une image et met a jour dt et le temps ecoule."""

    image = camera.lire()

    if image is None:
        return None, None, None, None

    now = time.perf_counter()

    dt = now - etat["previous_time"]
    etat["previous_time"] = now

    temps = now - etat["start"]

    return image, now, dt, temps


def mettre_a_jour_fps(etat, now):
    """Calcule le nombre d'images traitees par seconde."""

    etat["fps_count"] += 1

    if now - etat["fps_start"] >= 1.0:

        etat["fps"] = (
            etat["fps_count"] /
            (now - etat["fps_start"])
        )

        etat["fps_count"] = 0
        etat["fps_start"] = now

    return etat["fps"]


# ============================================================
# T2 / T3 - DETECTION
# ============================================================

def traiter_detection(image_h):
    """Detecte la bille sans modifier l'image."""

    centre, contour, mask = detecter(image_h)

    return centre, contour, mask


def dessiner_detection(image_h, contour, centre):
    """Dessine le contour et le centre de la bille."""

    if centre is not None:

        cv2.drawContours(
            image_h, [contour], -1, (255, 0, 0), 2
        )

        cv2.circle(
            image_h,
            tuple(map(int, centre)),
            4,
            (0, 0, 255),
            -1
        )


# ============================================================
# T4 - MESURE ET VITESSES BRUTES
# ============================================================

def calculer_mesure_et_vitesses(centre, now, etat):
    """Convertit la position en metres et calcule les vitesses brutes."""

    nan = float("nan")

    mesure = None
    Vxb = Vyb = nan

    if centre is not None:

        mesure = pixel_to_metre(*centre)

        if etat["previous_measure"] is not None:

            delta = now - etat["previous_measure_time"]

            if delta > 0:

                Vxb = (
                    mesure[0] - etat["previous_measure"][0]
                ) / delta

                Vyb = (
                    mesure[1] - etat["previous_measure"][1]
                ) / delta

        etat["previous_measure"] = mesure
        etat["previous_measure_time"] = now

    else:

        etat["previous_measure"] = None
        etat["previous_measure_time"] = None

    return mesure, Vxb, Vyb


# ============================================================
# T5 - FILTRE DE KALMAN
# ============================================================

def mettre_a_jour_kalman(mesure, now, dt, etat):
    """Reinitialise si necessaire puis met a jour le filtre."""

    if (
        etat["last_detection"] is not None
        and now - etat["last_detection"] > cfg.MAX_PREDICTION_TIME
    ):

        etat["kalman"] = KalmanBille()
        etat["last_detection"] = None

    if mesure is not None:
        etat["last_detection"] = now

    resultat = etat["kalman"].update(mesure, dt)

    covariance = etat["kalman"].covariance()

    return resultat, covariance


def extraire_etat_filtre(resultat):
    """Extrait la position et la vitesse estimees par Kalman."""

    nan = float("nan")

    if resultat is None:
        return nan, nan, nan, nan

    Xf, Yf, Vx, Vy = resultat

    return Xf, Yf, Vx, Vy


def dessiner_position_filtree(image_h, resultat, Xf, Yf, mesure):
    """Dessine la position estimee par le filtre."""

    if resultat is None:
        return

    centre_filtre = metre_to_pixel(Xf, Yf)

    couleur = (
        (0, 255, 0)
        if mesure is not None
        else (0, 255, 255)
    )

    cv2.circle(
        image_h,
        centre_filtre,
        7,
        couleur,
        2
    )


# ============================================================
# T6 - COMMUNICATION UDP
# ============================================================

def envoyer_donnees_udp(udp, resultat, covariance, mesure):
    """Envoie l'etat estime, la covariance et le statut de detection."""

    if udp is not None:
        udp.envoyer(
            resultat,
            covariance,
            mesure is not None
        )


# ============================================================
# T7 - GRAPHES
# ============================================================

def mettre_a_jour_graphes(graphes, temps, Vxb, Vx, Vyb, Vy):
    """Ajoute les vitesses brutes et filtrees aux graphes."""

    if graphes is not None:
        graphes.ajouter((temps, Vxb, Vx, Vyb, Vy))


# ============================================================
# T8 - ENREGISTREMENT
# ============================================================

def enregistrer_donnees(
    csv_file,
    temps,
    dt,
    temps_boucle_ms,
    mesure,
    Vxb,
    Vyb,
    resultat,
    covariance,
    fps
):
    """Enregistre les mesures, estimations et temps de boucle."""

    if csv_file is not None:

        csv_file.ajouter(
            temps,
            dt,
            temps_boucle_ms,
            mesure,
            (Vxb, Vyb),
            resultat,
            covariance,
            fps
        )


# ============================================================
# T9 - CONSTRUCTION DES INFORMATIONS VISUELLES
# ============================================================

def construire_textes(
    mesure, Vxb, Vyb, resultat, covariance, fps
):
    """Prepare les informations a afficher sur l'image RGB."""

    textes = [f"FPS = {fps:.1f}"]

    if mesure is not None:

        X, Y = mesure

        textes.extend([
            f"X = {X:.4f} m | Y = {Y:.4f} m",
            f"Vx brut = {Vxb:.3f} m/s",
            f"Vy brut = {Vyb:.3f} m/s"
        ])

    else:

        textes.append("Aucune bille detectee")

    if resultat is not None:

        Xf, Yf, Vx, Vy = resultat

        sigma_X = np.sqrt(max(covariance[0, 0], 0))
        sigma_Y = np.sqrt(max(covariance[1, 1], 0))

        textes.extend([
            f"Xf = {Xf:.4f} | Yf = {Yf:.4f} m",
            f"Vx filtre = {Vx:.3f} m/s",
            f"Vy filtre = {Vy:.3f} m/s",
            f"Sigma X = {sigma_X * 1000:.3f} mm",
            f"Sigma Y = {sigma_Y * 1000:.3f} mm"
        ])

    return textes


# ============================================================
# T10 - AFFICHAGE
# ============================================================

def afficher_textes(image, textes):
    """Dessine les informations de suivi sur l'image."""

    for i, texte in enumerate(textes):

        cv2.putText(
            image,
            texte,
            (10, 25 + i * 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            2
        )


def afficher_fenetres(image, image_h, mask):
    """Affiche les fenetres RGB, homographie et masque."""

    cv2.imshow("RGB", image)
    cv2.imshow("Homography", image_h)
    cv2.imshow("Green Mask", mask)


# ============================================================
# FERMETURE DES MODULES
# ============================================================

def fermer_modules(camera, graphes, csv_file, udp):
    """Ferme proprement toutes les ressources."""

    if camera is not None:
        camera.fermer()

    if graphes is not None:
        graphes.fermer()

    if csv_file is not None:
        csv_file.fermer()

    if udp is not None:
        udp.fermer()

    cv2.destroyAllWindows()


# ============================================================
# POINT D'ENTREE
# ============================================================

if __name__ == "__main__":

    mp.freeze_support()

    main()
