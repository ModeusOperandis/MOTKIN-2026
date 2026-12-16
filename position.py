import time
import math
from motkin_pcb import MotorUsbController

from kinematics import fk , ik
from kinematics import ik_solutions
import pygame  # Lit les entrées de la manette.


def joystick_to_rect(
    stick_x: float,
    stick_y: float,
    invert_y: bool = True,
    deadzone: float = 0.08,
) -> tuple[float, float]:
    """Projette (stick_x, stick_y) dans [-1, 1] vers (x, y) sur [-0.07, 0.07] x [0.06, 0.15]."""
    x_min, x_max = -0.07, 0.07
    y_min, y_max = 0.06, 0.15

    uy = -stick_y if invert_y else stick_y

    axes = []
    for raw in (stick_x, uy):
        clamped = max(-1.0, min(1.0, raw))
        if abs(clamped) < deadzone:
            axes.append(0.0)
        else:
            sign = 1.0 if clamped > 0 else -1.0
            scaled = (abs(clamped) - deadzone) / (1.0 - deadzone)
            axes.append(sign * min(1.0, scaled))

    nx, ny = axes
    x = x_min + ((nx + 1.0) * 0.5) * (x_max - x_min)
    y = y_min + ((ny + 1.0) * 0.5) * (y_max - y_min)
    return (x, y)
#Q1_max =
#Q2_max = 

# pygame.init()  # Initialise pygame et ses sous-systèmes.
# pygame.joystick.init()  # Initialise la détection et la lecture des joysticks.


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
#     # Arrête le programme avec une erreur explicite si aucune manette n'est trouvée.
#     if pygame.joystick.get_count() == 0:
#         raise RuntimeError("Aucune manette détectée.")

#     joystick = pygame.joystick.Joystick(0)  # Sélectionne la manette voulue.
#     joystick.init()  # Active la lecture de cette manette.

#     # Vérifie que la manette possède bien l'axe configuré plus haut.
#     if joystick.get_numaxes() <= 0:
#         raise RuntimeError(f"La manette ne possède pas l'axe {0}.")

#     print(f"Manette : {joystick.get_name()}")  # Affiche le nom de la manette connectée.
#     print("Bougez l'axe horizontal pour commander m0; Ctrl+C pour arrêter.")  # Rappelle les commandes.

     with MotorUsbController(port="COM7", timeout_ms=20, max_command_rate_hz=500) as robot:
         robot.initialize()
         [q0,q1]=ik(0,0,0.06,0.10,0.10)

         print(f"Stick: ({q0:.2f},{q1:.2f}))")

         while True:
#             for event in pygame.event.get():
#                 if event.type == pygame.JOYBUTTONDOWN:
#                     if event.button == 2:  # 2 = bouton X (Xbox) / Carré (PS) ; 0 = Croix (PS)
#                         print("X button was pressed! reseting robot.m0.q")
#                         robot.m0.q = 0.0

            Q0 = robot.m0.q
            Q1 = robot.m1.q

            #robot.m0.set(q=q0, v=0.1, kp=0.15, kd=0.01, iff=0.0)
           # robot.m1.set(q=q1, v=0.1, kp=0.15, kd=0.01, iff=0.0)

#            pygame.event.pump()
#            x_axis = joystick.get_axis(0)      # -1.0 (left) to 1.0 (right)
#            y_axis = joystick.get_axis(1)      # -1.0 (up) to 1.0 (down)
            print(f"Stick: ({Q0:.2f},{Q1:.2f}))")
            [x,y]=fk(Q0,Q1,0.06,0.10,0.10)
            print(f"position: ({x:.2f},{y:.2f}))")
            

            robot.update(wait_state=True, timeout_s=0.02)

except KeyboardInterrupt:
    print("\nArrêt du programme.")  # Affiche un message après l'appui sur Ctrl+C.

finally:
    pygame.quit()  # Ferme pygame, y compris si une erreur ou Ctrl+C interrompt le
