import cv2
import numpy as np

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

# Parametres du masque HSV
lower_green = np.array([35, 100, 50])
upper_green = np.array([90, 255, 255])

# Noyau pour la suppression du bruit
kernel = np.ones((5, 5), np.uint8)

# T4 : Dimensions du terrain en metres
L = 0.384
l = 0.164


# T4.1 : Points de reference du terrain
P1 = np.array([10, 110])
P2 = np.array([630, 110])
P3 = np.array([630, 370])
P4 = np.array([10, 370])


try:
    while True:
        ret, color_image = cap.read()

        if not ret:
            break

        # T2 : Masque de couleur verte
        hsv = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)

        mask = cv2.inRange(hsv, lower_green, upper_green)

        # Fermeture des trous
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        # T3 : Detection du centre de la bille
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        if len(contours) > 0:
            contour = max(contours, key=cv2.contourArea)

            (x, y), radius = cv2.minEnclosingCircle(contour)

            x = int(x)
            y = int(y) 

            # T4 : Changement de repere
            X = x - 320
            Y = 240 - y


            # Contour bleu
            cv2.drawContours(color_image, [contour],
                             -1, (255, 0, 0), 2)

            # Cercle vert
            cv2.circle(color_image, (x, y),
                       int(radius), (0, 255, 0), 2)

            # Centre rouge
            cv2.circle(color_image, (x, y),
                       3, (0, 0, 255), -1)

            # Affichage des coordonnees sur l'image
            cv2.putText(color_image, f"x = {x}, y = {y}",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 0, 255), 2)


            cv2.putText(color_image, f"X = {X}, Y = {Y}",
            (10, 60), cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 0, 255), 2)


        # T4 : Repere fixe du terrain
        O = (320, 240)

        cv2.arrowedLine(color_image, O,
                        (420, 240), (255, 255, 255), 2)

        cv2.arrowedLine(color_image, O,
                        (320, 140), (255, 255, 255), 2)

        cv2.putText(color_image, "O", (305, 260),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (255, 255, 255), 2)

        cv2.putText(color_image, "X", (425, 240),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (255, 255, 255), 2)

        cv2.putText(color_image, "Y", (320, 130),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (255, 255, 255), 2)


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