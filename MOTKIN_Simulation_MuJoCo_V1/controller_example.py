"""Démonstration de l'interface : suit l'ordonnée de la bille.
Ce n'est pas la stratégie finale du groupe."""
import math


def update(sim, state):
    ball = state["ball"]
    x, y = ball["position_m"]
    vx, vy = ball["velocity_m_s"]
    y = max(-0.055, min(0.055, y))
    for side, sign in (("left", 1), ("right", -1)):
        # Approche du centre si la bille vient vers le robot.
        approaching = vx * sign < 0 and x * sign < 0
        near = abs(x) > 0.065
        local_x = (-0.100 if approaching and near else -0.125) * sign
        sim.set_target(side, local_x, y)
