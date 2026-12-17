import math
import time

import numpy as np

from kinematics import fk, ik_solutions, jacobian


def aller_vers(robot, x, y, vitesse_max=0.4, kp=6.0, kd=0.2, frequence=200.0):
    """Amène la raquette en (x, y) (mètres), en ligne droite, à vitesse limitée.

    Contraintes respectées :
      - le point et tout le trajet restent dans la zone utile (atteignable + au-dessus du terrain) ;
      - pas de posture proche d'une singularité, coudes qui ne basculent jamais ;
      - vitesse de la raquette <= vitesse_max (m/s) ;
      - arrêt immédiat si le bras ne suit pas.
    Tout est vérifié AVANT de bouger : si un point est interdit, le robot ne bouge pas.
    Rend la position mesurée (x, y) à l'arrivée, ou None si le mouvement est refusé ou arrêté.
    """
    # --- 0. géométrie et zone (mètres) : à vérifier sur la maquette
    L1, L2, D = 0.06, 0.10, 0.10
    Y_MIN = 0.048 + 0.0105 + 0.005          # bord du terrain + rayon raquette + marge
    X_MAX = 0.082 - 0.0105 - 0.005          # demi-largeur du terrain - rayon raquette - marge
    R_MIN, R_MAX = abs(L2 - L1) + 0.005, L1 + L2 - 0.005
    periode = 1.0 / frequence

    def dans_zone(px, py):
        r1, r2 = math.hypot(px + D / 2, py), math.hypot(px - D / 2, py)
        return R_MIN <= r1 <= R_MAX and R_MIN <= r2 <= R_MAX and py >= Y_MIN and abs(px) <= X_MAX

    def coudes(q, p):                       # de quel côté est chaque coude
        return tuple(math.copysign(1.0, L1 * math.sin(q[i]) * p[1] - L1 * math.cos(q[i]) * (p[0] - mx))
                     for i, mx in enumerate((-D / 2, D / 2)))

    # --- 1. où est la raquette maintenant ?
    robot.update()
    q_dep = np.array([robot.m0.q, robot.m1.q])
    try:
        x0, y0 = fk(float(q_dep[0]), float(q_dep[1]), L1, L2, D)
    except ValueError:
        print("Position actuelle inconnue (vérifie l1, l2, d et le zéro des encodeurs).")
        return None
    if not dans_zone(x0, y0):
        print(f"Raquette hors zone ({x0*1000:.0f} ; {y0*1000:.0f}) mm : ramène-la à la main vers le milieu.")
        return None
    if not dans_zone(x, y):
        print(f"Point ({x*1000:.0f} ; {y*1000:.0f}) mm hors zone : mouvement refusé.")
        return None
    mode = coudes(q_dep, (x0, y0))

    # --- 2. trajet en ligne droite, découpé en pas de vitesse_max * période ; on vérifie chaque point
    distance = math.hypot(x - x0, y - y0)
    n = max(1, math.ceil(distance / (vitesse_max * periode)))
    trajet_q = []
    q_prec = q_dep
    for k in range(1, n + 1):
        px, py = x0 + (x - x0) * k / n, y0 + (y - y0) * k / n
        try:
            sols = [s for s in ik_solutions(px, py, L1, L2, D) if coudes(s, (px, py)) == mode]
        except ValueError:
            sols = []
        if not sols:
            print(f"Trajet impossible près de ({px*1000:.0f} ; {py*1000:.0f}) mm : mouvement refusé.")
            return None
        sols = [q_prec + (s - q_prec + math.pi) % (2 * math.pi) - math.pi for s in sols]   # pas de tour complet
        q = min(sols, key=lambda s: float(np.linalg.norm(s - q_prec)))
        if np.max(np.abs(q - q_prec)) > 0.5 or \
                np.linalg.svd(jacobian(*q, L1, L2, D), compute_uv=False)[-1] < 0.01:
            print(f"Singularité ou saut près de ({px*1000:.0f} ; {py*1000:.0f}) mm : mouvement refusé.")
            return None
        trajet_q.append(q)
        q_prec = q

    # --- 3. on suit le trajet à cadence fixe : q* = angles du point, v* = variation / période
    prochain = time.perf_counter()
    q_prec = q_dep
    for i in range(n + int(0.5 / periode)):          # le trajet, puis au plus 0,5 s pour se stabiliser
        q_cons = trajet_q[min(i, n - 1)]
        v_cons = (q_cons - q_prec) / periode if i < n else np.zeros(2)
        q_prec = q_cons
        robot.m0.set(q=float(q_cons[0]), v=float(v_cons[0]), kp=kp, kd=kd, iff=0.0)
        robot.m1.set(q=float(q_cons[1]), v=float(v_cons[1]), kp=kp, kd=kd, iff=0.0)
        robot.update()

        q_mes = np.array([robot.m0.q, robot.m1.q])
        if np.max(np.abs(q_cons - q_mes)) > 0.6:     # sécurité : le bras ne suit pas
            for m in (robot.m0, robot.m1):
                m.set(kp=0.0, kd=0.0, iff=0.0)
            robot.update()
            print("Le bras ne suit pas : moteurs libérés.")
            return None
        if i >= n and np.max(np.abs(q_cons - q_mes)) < 0.005:   # arrivé et stable
            break

        prochain += periode
        attente = prochain - time.perf_counter()
        if attente > 0:
            time.sleep(attente)

    xm, ym = fk(float(q_mes[0]), float(q_mes[1]), L1, L2, D)
    print(f"Arrivé : demandé ({x*1000:.1f} ; {y*1000:.1f}) mm, mesuré ({xm*1000:.1f} ; {ym*1000:.1f}) mm")
    return float(xm), float(ym)