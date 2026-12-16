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

# Get image dimensions
ret, frame = cap.read()
h, w = frame.shape[:2]

# Approximate camera matrix
camera_matrix = np.array([
    [w, 0, w / 2],
    [0, w, h / 2],
    [0, 0, 1]
], dtype=np.float64)

#Parametres de Correction du distortion
dist_coeffs = np.array([-0.2, -0.17, 0, 0, 0.48], dtype=np.float64)

# Parametres du masque HSV
lower_green = np.array([35, 100, 50])
upper_green = np.array([90, 255, 255])

# Noyau pour la suppression du bruit
kernel = np.ones((5, 5), np.uint8)

# T4 : Dimensions du terrain en metres
L_m = 0.384
l_m = 0.164

# T4 : Dimensions du terrain en pixel
L_pixel = 630 - 20
l_pixel = 410 - 130


# T4.1 : Points de reference du terrain
P1 = np.array([20, 130])
P2 = np.array([630, 130])
P3 = np.array([630, 410])
P4 = np.array([20, 410])

points_pixel = np.array([[20, 130], [630, 130], [630, 410], [20, 410]], dtype=np.float32)
points_m = np.array([[-0.082, -0.192],[0.082, 0.192],[-0.082, 0.192],[0.082, -0.192]],dtype=np.float32)

H = cv2.getPerspectiveTransform(points_pixel,points_m)

print(H)





try:
    while True:
        ret, color_image = cap.read()
        #Correction du distort
        color_image = cv2.undistort(color_image, camera_matrix, dist_coeffs)

        if not ret:
            break

        color_image = cv2.flip(color_image, -1)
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


            ## T4 : Changement de repere
            # X = x - 320
            #Y = 240 - y

            # Contour bleu
            cv2.drawContours(color_image, [contour],
                             -1, (255, 0, 0), 2)

            # Cercle vert
            cv2.circle(color_image, (x, y),
                       int(radius), (0, 255, 0), 2)

            # Centre rouge
            cv2.circle(color_image, (x, y),
                       3, (0, 0, 255), -1)
            
            # Zone de travail
            cv2.line(color_image, (20,130), (630, 130), (255, 255, 0), 3)
            cv2.line(color_image, (20,410), (630, 410), (255, 255, 0), 6)
            #cv2.line(color_image, (50, 50), (250, 50), (255, 0, 0), 3)
            #cv2.line(color_image, (50, 50), (250, 50), (255, 0, 0), 3)

            # Affichage des coordonnees sur l'image
            cv2.putText(color_image, f"Pixel_x = {x}, Pixel_y = {y}",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 0, 255), 2)


            pt_pixel = np.float32(np.array([x,y]))
            (X,Y) = cv2.perspectiveTransform(pt_pixel,H)
            #X = (0.384/610)*(y-305)
            #Y = (0.164/280)*(x-305)

            cv2.putText(color_image, f"X = {X}, Y = {Y}",
            (10, 60), cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 0, 255), 2)

        # T4 : Repere fixe du terrain
        O = (305, 140)

        cv2.arrowedLine(color_image, O,
                        (365, 140), (255, 255, 255), 2)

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