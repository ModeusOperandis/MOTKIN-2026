import time
import math
from turtle import pos
from motkin_pcb import MotorUsbController

from kinematics import fk , ik
from kinematics import ik_solutions
import pygame  # Lit les entrées de la manette.

pygame.init()  # Initialise pygame et ses sous-systèmes.
pygame.joystick.init()  # Initialise la détection et la lecture des joysticks.
#Q1_max =
#Q2_max = 

def position_rect():
    pygame.event.pump()
    raw_x = joystick.get_axis(0)
    raw_y = -joystick.get_axis(1)

    nx = 0.0 if abs(raw_x) < 0.08 else max(-1.0, min(1.0, raw_x))
    ny = 0.0 if abs(raw_y) < 0.08 else max(-1.0, min(1.0, raw_y))

    x = -0.07 + ((nx + 1.0) * 0.5) * (0.07 - (-0.07))
    y = 0.06 + ((ny + 1.0) * 0.5) * (0.15 - 0.06)
    return (x, y)

def pos_reel():
    [x,y]= position_rect()
    if y < 0.10:
        return (x,y)
    elif x > 0 :
        if y < -0.6*x + 0.15 :
            return (x,y)
        else:
            y1=-0.6*x + 0.15
            x1=(y-0.15)/(-0.6)
            return(((x1+x)/2),((y1+y)/2))
    else:
        if y <= 0.6*x + 0.15 :
            return (x,y)
        else:
            y1=0.6*x + 0.15
            x1=(y-0.15)/(0.6)
            return(((x1+x)/2),((y1+y)/2))        

# def joystick_to_angle(x: float, y: float, deadzone: float = 0.08) -> float:
#     """
#     Convertit (x, y) en angle continu en radians (sens inversé, offset -90°) sans saut entre 0 et 2*pi.
#     Conserve le dernier angle valide si le stick revient au centre.
#     """
#     offset = -math.pi / 2

#     if not hasattr(joystick_to_angle, "total_angle"):
#         joystick_to_angle.total_angle = 0.0
#         joystick_to_angle.last_raw = None

#     if math.hypot(x, y) < deadzone:
#         return joystick_to_angle.total_angle + offset

#     # Sens de rotation inversé : y au lieu de -y
#     raw_angle = math.atan2(y, x)

#     if joystick_to_angle.last_raw is None:
#         joystick_to_angle.last_raw = raw_angle
#         joystick_to_angle.total_angle = raw_angle
#         return joystick_to_angle.total_angle + offset

#     # Calcul du plus court écart angulaire pour éviter le saut de 2*pi
#     delta = (raw_angle - joystick_to_angle.last_raw + math.pi) % (2 * math.pi) - math.pi

#     joystick_to_angle.total_angle += delta
#     joystick_to_angle.last_raw = raw_angle
#     return joystick_to_angle.total_angle + offset
try:
    # Arrête le programme avec une erreur explicite si aucune manette n'est trouvée.
    if pygame.joystick.get_count() == 0:
        raise RuntimeError("Aucune manette détectée.")

    joystick = pygame.joystick.Joystick(0)  # Sélectionne la manette voulue.
    joystick.init()  # Active la lecture de cette manette.

    # Vérifie que la manette possède au moins les deux axes horizontaux/verticaux.
    if joystick.get_numaxes() < 2:
        raise RuntimeError("La manette doit posséder au moins deux axes.")

    print(f"Manette : {joystick.get_name()}")
    print("Déplacez les axes pour commander la position; Ctrl+C pour arrêter.")

    with MotorUsbController(port="COM7", timeout_ms=20, max_command_rate_hz=500) as robot:
        robot.initialize()

        while True:
            [x, y] = pos_reel()

            print(f"position: ({x:.2f},{y:.2f}))")
            [q0,q1]=ik(x-0.01,y-0.01,0.06,0.10,0.1)
            robot.m0.set(q=q0, v=0, kp=2, kd=0.1, iff=0.0)
            robot.m1.set(q=q1, v=0, kp=2, kd=0.1, iff=0.0)

            # robot.m0.set(q=q0, v=0.1, kp=0.15, kd=0.01, iff=0.0)
            # robot.m1.set(q=q1, v=0.1, kp=0.15, kd=0.01, iff=0.0)
            robot.update(wait_state=True, timeout_s=0.02)

except KeyboardInterrupt:
    print("\nArrêt du programme.")  # Affiche un message après l'appui sur Ctrl+C.

finally:
    pygame.quit()  # Ferme pygame, y compris si une erreur ou Ctrl+C interrompt le
