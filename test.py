import time
import math
from motkin_pcb import MotorUsbController

from kinematics import fk, ik, jacobian
import pygame  # Lit les entrées de la manette.

pygame.init()  # Initialise pygame et ses sous-systèmes.
pygame.joystick.init()  # Initialise la détection et la lecture des joysticks.

G = (0.06, 0.10, 0.1)   # l1, l2, d (m)


def position_rect():
    pygame.event.pump()
    raw_x = joystick.get_axis(0)
    raw_y = -joystick.get_axis(1)

    nx = max(-1.0, min(1.0, raw_x * 1.5))
    ny = max(-1.0, min(1.0, raw_y * 1.4))

    x = -0.07 + (nx + 1.0) * 0.07
    y = 0.06 + (ny + 1.0) * 0.045
    return (x, y)


def pos_reel():
    # rend les valeurs de la manette et les convertit en position dans le repère du robot, en respectant les limites du robot
    [x, y] = position_rect()
    if y < 0.10:
        return (x, y)
    elif x > 0:
        if y < -0.6923 * x + 0.145:
            return (x, y)
        else:
            y1 = -0.6923 * x + 0.145
            x1 = (y - 0.145) / (-0.6923)
            return (((x1 + x) / 2), ((y1 + y) / 2))
    else:
        if y <= 0.6923 * x + 0.145:
            return (x, y)
        else:
            y1 = 0.6923 * x + 0.145
            x1 = (y - 0.145) / (0.6923)
            return (((x1 + x) / 2), ((y1 + y) / 2))


def send_position(x, y):
    # Calcul des angles des moteurs à partir de la position (x, y) en utilisant l'IK
    [q0, q1] = ik(x, y, *G)
    robot.m0.set(q=q0, v=0, kp=1, kd=0.05, iff=0.0)
    robot.m1.set(q=q1, v=0, kp=1, kd=0.05, iff=0.0)


# ---- NOUVEAU : limitation de la vitesse de la raquette ----
VMAX = 3
    # vitesse max de la raquette (m/s)
xc, yc, t_prec = 0.0, 0.1, 0.0


def limiter_vitesse(x, y):
    # avance la consigne (xc, yc) vers (x, y) d'au plus VMAX * dt à chaque tour
    global xc, yc, t_prec
    t = time.monotonic()
    dt = min(t - t_prec, 0.05)
    t_prec = t
    dx, dy = x - xc, y - yc
    d = math.hypot(dx, dy)
    pas = VMAX * dt
    if d > pas:                 # cible trop loin : on avance seulement d'un pas
        xc += dx / d * pas
        yc += dy / d * pas
    else:                       # cible assez proche : on y va directement
        xc, yc = x, y
    return xc, yc
# -----------------------------------------------------------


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

    with MotorUsbController(port="COM9", timeout_ms=20, max_command_rate_hz=500) as robot:
        robot.initialize()

        # NOUVEAU : la consigne part de la position actuelle de la raquette (pas de saut au démarrage)
        xc, yc = fk(robot.m0.q, robot.m1.q, *G)
        t_prec = time.monotonic()

        n = 0
        while True:
            v0 = robot.m0.v
            v1 = robot.m1.v

            Q0 = robot.m0.q
            Q1 = robot.m1.q

            try:
                j = jacobian(Q0, Q1, *G)
                [xdot, ydot] = j @ [v0, v1]
            except ValueError:          # bras alignés (singularité) : jacobienne non définie
                xdot = ydot = 0.0

            i0 = robot.m0.i
            i1 = robot.m1.i

            [x, y] = pos_reel()                 # position demandée par la manette
            [x, y] = limiter_vitesse(x, y)      # NOUVEAU : consigne limitée à VMAX
            send_position(x, y)
            robot.update(wait_state=True, timeout_s=0.02)

            n += 1
            if n % 50 == 0:                     # NOUVEAU : affichage 1 tour sur 50 (la boucle reste rapide)
                print(f"consigne: ({x:.3f},{y:.3f}) m   vitesse: ({xdot:.2f},{ydot:.2f}) m/s   courants: ({i0:.2f},{i1:.2f}) A")

except KeyboardInterrupt:
    print("\nArrêt du programme.")  # Affiche un message après l'appui sur Ctrl+C.

finally:
    pygame.quit()  # Ferme pygame, y compris si une erreur ou Ctrl+C interrompt le programme.