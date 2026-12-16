import pygame
import time

# Initialisation de pygame et du module joystick
pygame.init()
pygame.joystick.init()

# Vérification qu'une manette est bien détectée
if pygame.joystick.get_count() == 0:
    print("Aucune manette détectée.")
    exit()

# Connexion à la première manette trouvée
manette = pygame.joystick.Joystick(0)
manette.init()
print(f"Manette connectée : {manette.get_name()}")

try:
    while True:
        # Indispensable pour mettre à jour les valeurs de la manette
        pygame.event.pump()

        # Lecture des axes (sticks gauche/droit et gâchettes L2/R2)
        axes = [round(manette.get_axis(i), 2) for i in range(manette.get_numaxes())]
        
        # Lecture des boutons (0 = relâché, 1 = appuyé)
        boutons = [manette.get_button(i) for i in range(manette.get_numbuttons())]

        print(f"Axes : {axes} | Boutons : {boutons}")
        time.sleep(0.1)

except KeyboardInterrupt:
    print("\nArrêt du programme.")
finally:
    pygame.quit()
