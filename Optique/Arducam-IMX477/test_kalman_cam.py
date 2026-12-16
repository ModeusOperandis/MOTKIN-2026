import cv2
import numpy as np
import time
from kalman_bille import KalmanBille

# T1 : Acquisition video
cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)

cap.set(cv2.CAP_PROP_FOURCC,
        cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 90)

if not cap.isOpened():
    print("Erreur camera")
    exit()

# Parametres HSV : bille verte
lower_green = np.array([35, 100, 50])
upper_green = np.array([90, 255, 255])

kernel = np.ones((5, 5), np.uint8)

# Criteres de validation T3
min_area = 50
min_circularity = 0.65

# T5 : Initialisation de Kalman
kalman = KalmanBille()

previous_time = time.perf_counter()
last_detection = None

try:
    while True:
        ret, color_image = cap.read()

        if not ret:
            break

        # Temps entre deux images
        current_time = time.perf_counter()
        dt = current_time - previous_time
        previous_time = current_time

        # T2 : Masque de couleur verte
        hsv = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)

        mask = cv2.inRange(hsv, lower_green, upper_green)

        mask = cv2.morphologyEx(
            mask, cv2.MORPH_CLOSE, kernel
        )

        # T3 : Detection des contours
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        valid_contours = []
        mesure = None

        for contour in contours:

            area = cv2.contourArea(contour)

            if area < min_area:
                continue

            perimeter = cv2.arcLength(contour, True)

            if perimeter == 0:
                continue

            circularity = (
                4 * np.pi * area / perimeter**2
            )

            if circularity >= min_circularity:
                valid_contours.append(contour)

        # Validation de la detection
        if len(valid_contours) > 0:

            contour = max(
                valid_contours, key=cv2.contourArea
            )

            (x, y), radius = cv2.minEnclosingCircle(contour)

            mesure = (x, y)
            last_detection = current_time

            # Contour bleu
            cv2.drawContours(
                color_image, [contour],
                -1, (255, 0, 0), 2
            )

            # Centre mesure : rouge
            cv2.circle(
                color_image, (int(x), int(y)),
                4, (0, 0, 255), -1
            )

        # Reinitialisation apres 300 ms sans detection
        if (last_detection is not None
                and current_time - last_detection > 0.3):

            kalman = KalmanBille()
            last_detection = None

        # T5 : Filtrage de Kalman
        resultat = kalman.update(mesure, dt)

        if resultat is not None:

            xf, yf, vx, vy = resultat

            if mesure is not None:

                # Position estimee : cercle vert
                cv2.circle(
                    color_image, (int(xf), int(yf)),
                    7, (0, 255, 0), 2
                )

                print(
                    f"Mesure : ({x:.2f}, {y:.2f}) px | "
                    f"Kalman : ({xf:.2f}, {yf:.2f}) px | "
                    f"Vitesse : ({vx:.2f}, {vy:.2f}) px/s"
                )

            else:

                # Prediction seule : cercle jaune
                cv2.circle(
                    color_image, (int(xf), int(yf)),
                    7, (0, 255, 255), 2
                )

                print("Prediction seule : bille non detectee")

            # Affichage de la vitesse
            cv2.putText(
                color_image,
                f"Vx={vx:.1f} Vy={vy:.1f} px/s",
                (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (0, 255, 0), 1
            )

        else:
            print("Aucune bille detectee")

        # Affichage
        cv2.imshow("RGB", color_image)
        cv2.imshow("Green Mask", mask)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

except KeyboardInterrupt:
    print("Arret demande")

finally:
    cap.release()
    cv2.destroyAllWindows()

 