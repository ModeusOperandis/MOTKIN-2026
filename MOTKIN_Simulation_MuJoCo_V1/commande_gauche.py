"""Test de réception des données de la bille, dans la simulation V1."""

dernier_affichage = -1.0


def update(sim, state):
    global dernier_affichage

    t = state["time_s"]
    x, y = state["ball"]["position_m"]
    vx, vy = state["ball"]["velocity_m_s"]

    # Affichage toutes les 100 ms pour ne pas saturer le terminal.
    if t < dernier_affichage:
        dernier_affichage = -1.0
    if t - dernier_affichage >= 0.1:
        print(f"t = {t:.2f} s | x = {x:.4f} m | y = {y:.4f} m"
              f" | vx = {vx:.4f} m/s | vy = {vy:.4f} m/s")
        dernier_affichage = t

    # Insérer ici le futur code de commande du robot gauche.
