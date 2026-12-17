"""Piloter la pointe du cinq-barres à la manette, en temps réel (Windows ou Linux).

Lancer depuis la racine du dépôt, dans le .venv :
    python -m mes_essais.manette_reel --test-manette   1) voir les numéros des axes et boutons
    python -m mes_essais.manette_reel --simulation     2) robot simulé dans une fenêtre, sans la maquette
    python -m mes_essais.manette_reel --libre          3) maquette branchée, moteurs libres : vérifier la position
    python -m mes_essais.manette_reel --diagnostic     4) petit mouvement de chaque moteur (test de la carte)
    python -m mes_essais.manette_reel                  5) maquette pilotée à la manette

Chaîne à chaque période (200 Hz) :
  stick -> cible (x, y) -> zone utile (anneaux + table) -> IK continue -> q*, v*
  -> USB -> carte : Iq = kp(q* - q) + kd(v* - v), à 20 kHz dans le firmware.

Sécurités : prise en main seulement si la pointe est dans la zone, cible toujours dans la zone,
pas de posture proche d'une singularité, vitesse limitée, gains montés en 0,5 s, arrêt si le bras est bloqué,
watchdog de 20 ms dans la carte, arrêt par Start, fermeture de la fenêtre ou Ctrl+C.
"""

import argparse
import math
import os
import statistics
import sys
import time

import numpy as np

from kinematics import fk, ik, ik_solutions, jacobian

# ----------------------------------------------------------- géométrie et zone (mètres)
L1, L2, D = 0.06, 0.10, 0.10          # à vérifier sur la maquette
Y_BORD = 0.048                         # distance ligne des moteurs -> bord du terrain (à mesurer)
DEMI_LARGEUR = 0.082                   # demi-largeur intérieure du terrain (à mesurer)
R_RAQUETTE = 0.0105                    # rayon de la raquette (plan)
MARGE = 0.005                          # marge de sécurité en plus
SIGMA_MIN = 0.01                       # m/rad : refuse les postures proches d'une singularité


def zone_utile(x, y):
    """Étape 2 + 3 : les deux anneaux ET la pointe au-dessus du terrain."""
    r1 = math.hypot(x + D / 2, y)
    r2 = math.hypot(x - D / 2, y)
    rmin, rmax = abs(L2 - L1) + MARGE, L1 + L2 - MARGE
    return (rmin <= r1 <= rmax and rmin <= r2 <= rmax
            and y >= Y_BORD + R_RAQUETTE + MARGE
            and abs(x) <= DEMI_LARGEUR - R_RAQUETTE - MARGE)


def mode_coudes(q, p):
    """Signe du produit vectoriel bras moteur x (pointe - moteur), pour chaque côté.

    Il dit de quel côté de la droite moteur-pointe se trouve chaque coude.
    On le garde constant, comme drawing/cnrs.py, pour que les coudes ne basculent jamais.
    """
    out = []
    for i, mx in enumerate((-D / 2, D / 2)):
        ax, ay = L1 * math.sin(q[i]), L1 * math.cos(q[i])
        tx, ty = p[0] - mx, p[1]
        out.append(math.copysign(1.0, ax * ty - ay * tx))
    return tuple(out)


MODE = {"coudes": None}  # fixé à la prise en main


def ik_continue(p, q_prec):
    """Solution d'IK de même mode de coudes, la plus proche de la précédente."""
    try:
        sols = ik_solutions(p[0], p[1], L1, L2, D)
    except ValueError:
        return None
    if MODE["coudes"] is not None:
        sols = [s for s in sols if mode_coudes(s, p) == MODE["coudes"]]
        if not sols:
            return None
    sols = [q_prec + (s - q_prec + math.pi) % (2 * math.pi) - math.pi for s in sols]
    return min(sols, key=lambda q: float(np.linalg.norm(q - q_prec)))


def admissible(p, q_prec):
    if not zone_utile(*p):
        return None
    q = ik_continue(p, q_prec)
    if q is None or np.max(np.abs(q - q_prec)) > 0.5:
        return None
    try:
        if np.linalg.svd(jacobian(*q, L1, L2, D), compute_uv=False)[-1] < SIGMA_MIN:
            return None
    except ValueError:
        return None
    return q


def pointe(q):
    try:
        return fk(float(q[0]), float(q[1]), L1, L2, D)
    except ValueError:
        return None


# ----------------------------------------------------------- robot réel ou simulé
def trouver_port():
    """Port série de la carte (la bibliothèque ne le trouve seule que sous Linux)."""
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    for p in ports:
        if p.vid == 0x2E8A:  # identifiant USB de Raspberry Pi (Pico)
            return p.device
    if len(ports) == 1:
        return ports[0].device
    noms = ", ".join(f"{p.device} ({p.description})" for p in ports) or "aucun"
    sys.exit(f"Carte non trouvée. Ports vus : {noms}. Indique-le avec --port COM5")


class _M:
    def __init__(self, q):
        self.q, self.v, self.i = q, 0.0, 0.0
        self.q_target, self.v_target, self.kp, self.kd, self.iff = q, 0.0, 0.0, 0.0, 0.0

    def set(self, q=None, v=None, kp=None, kd=None, iff=None, enabled=True):
        for nom, val in (("q_target", q), ("v_target", v), ("kp", kp), ("kd", kd), ("iff", iff)):
            if val is not None:
                setattr(self, nom, val)


class RobotSimule:
    """Même interface utile que MotorUsbController. Inertie et courant max supposés."""
    KT, J, IMAX = 0.062, 2e-4, 1.0

    def __init__(self):
        q = ik(0.0, 0.10, L1, L2, D)
        self.m0, self.m1, self.t, self.latency_ms = _M(q[0]), _M(q[1]), time.perf_counter(), 0.0

    def __enter__(self):
        return self

    def __exit__(self, *_):
        print("\n[simulation] moteurs désactivés")

    def initialize(self):
        self.t = time.perf_counter()

    def update(self, **_):
        now = time.perf_counter()
        dt, self.t = min(0.05, now - self.t), now
        n = max(1, int(dt / 0.0005))
        for _ in range(n):
            for m in (self.m0, self.m1):
                m.i = max(-self.IMAX, min(self.IMAX, m.kp * (m.q_target - m.q) + m.kd * (m.v_target - m.v) + m.iff))
                m.v += (self.KT * m.i - 2e-4 * m.v) / self.J * dt / n   # frottement visqueux supposé
                m.q += m.v * dt / n


def ouvrir_robot(a):
    if a.simulation:
        return RobotSimule()
    from motkin_pcb import MotorUsbController
    port = a.port or trouver_port()
    print(f"Carte sur {port}")
    return MotorUsbController(port=port, timeout_ms=20, max_command_rate_hz=2 * a.frequence)


# ----------------------------------------------------------- manette
def ouvrir_manette(obligatoire):
    os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
    import pygame
    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() == 0:
        if obligatoire:
            sys.exit("Aucune manette détectée. Branche-la (USB ou Bluetooth) puis relance.")
        return pygame, None
    js = pygame.joystick.Joystick(0)
    js.init()
    print(f"Manette : {js.get_name()} ({js.get_numaxes()} axes, {js.get_numbuttons()} boutons)")
    return pygame, js


def test_manette():
    pygame, js = ouvrir_manette(True)
    print("Bouge les sticks, appuie sur les boutons. Ctrl+C pour quitter.")
    try:
        while True:
            pygame.event.pump()
            axes = " ".join(f"{i}:{js.get_axis(i):+.2f}" for i in range(js.get_numaxes()))
            b = [i for i in range(js.get_numbuttons()) if js.get_button(i)]
            sys.stdout.write(f"\raxes {axes}   boutons enfoncés {b}          ")
            sys.stdout.flush()
            time.sleep(0.05)
    except KeyboardInterrupt:
        print()


def lire(pygame, js, a, t):
    """(sx, sy) : sx droite +, sy avant +. Stick gauche, sinon flèches ou ZQSD du clavier."""
    sx = sy = 0.0
    if js is not None:
        sx, sy = js.get_axis(a.axe_x), -js.get_axis(a.axe_y)
        if a.inverser_y:
            sy = -sy
        if math.hypot(sx, sy) < 0.12:
            sx = sy = 0.0
    if sx == 0.0 and sy == 0.0 and pygame.display.get_init() and pygame.display.get_surface():
        k = pygame.key.get_pressed()
        sx = (k[pygame.K_RIGHT] or k[pygame.K_d]) - (k[pygame.K_LEFT] or k[pygame.K_q] or k[pygame.K_a])
        sy = (k[pygame.K_UP] or k[pygame.K_z] or k[pygame.K_w]) - (k[pygame.K_DOWN] or k[pygame.K_s])
    return float(sx), float(sy)


def sommet():
    """Point le plus en avant de l'intersection des deux cercles extérieurs (x = 0), ramené dans la zone.

    Cercles de rayon l1 + l2 (moins la marge) centrés sur les moteurs : ils se coupent sur l'axe x = 0
    à y = sqrt(R^2 - (d/2)^2), soit 146,7 mm avec R = 155 mm.
    """
    r = L1 + L2 - MARGE
    y = math.sqrt(r * r - (D / 2) ** 2)
    while y > 0 and not zone_utile(0.0, y):
        y -= 0.0005
    return np.array([0.0, y])


def but_frappe_directe(depart, q_depart, v_pointe_max, v_moteur_max):
    """Frappe DIRECTE : poussée droit devant (vers +y) depuis la position actuelle, au même x.

    On cherche le point le plus en avant de la zone à ce x, puis on recule de 2 mm
    tant que la poussée en ligne droite n'est pas possible (trajet hors zone, singularité...).
    Renvoie (frappe, but), ou (None, None) si aucune poussée n'est possible depuis ici.
    """
    x = float(depart[0])
    y = L1 + L2                                   # au-delà de toute position atteignable
    while y > depart[1] and not zone_utile(x, y):
        y -= 0.0005                               # premier point de la zone, en descendant
    while y > depart[1] + 0.005:                  # au moins 5 mm de poussée
        but = np.array([x, y])
        frappe = preparer_frappe(depart, q_depart, but, v_pointe_max, v_moteur_max)
        if frappe is not None:
            return frappe, but
        y -= 0.002
    return None, None


def preparer_frappe(depart, q_depart, but, v_pointe_max, v_moteur_max, n=25):
    """Pré-calcule la poussée en ligne droite de depart à but.

    On échantillonne le segment, on calcule les angles de chaque point (IK continue, même mode de coudes),
    puis on choisit la durée T pour que ni la pointe ni les moteurs ne dépassent leur vitesse max.
    Profil quintique s(u) = 10u^3 - 15u^4 + 6u^5 : sa pente max vaut 1,875 en u = 0,5.
    """
    s_grille = np.linspace(0.0, 1.0, n + 1)
    pts = depart + np.outer(s_grille, but - depart)
    qs = [np.array(q_depart, dtype=float)]
    for p in pts[1:]:
        q = admissible(p, qs[-1])
        if q is None:
            return None
        qs.append(q)
    qs = np.array(qs)
    dq_ds = np.abs(np.diff(qs, axis=0)).max() * n           # rad par unité de s, au pire endroit
    longueur = float(np.linalg.norm(but - depart))
    T = max(0.08, 1.875 * longueur / v_pointe_max, 1.875 * dq_ds / v_moteur_max)
    return {"s": s_grille, "pts": pts, "q": qs, "T": T}


def etat_frappe(frappe, t):
    """(point, q*, v*, terminé) à l'instant t de la poussée."""
    u = min(1.0, max(0.0, (t - frappe["t0"]) / frappe["T"]))
    s_u = u ** 3 * (10 - 15 * u + 6 * u * u)
    ds_dt = 30 * u * u * (1 - u) ** 2 / frappe["T"]
    g = frappe["s"]
    q = np.array([np.interp(s_u, g, frappe["q"][:, k]) for k in range(2)])
    p = np.array([np.interp(s_u, g, frappe["pts"][:, k]) for k in range(2)])
    i = min(int(s_u * (len(g) - 1)), len(g) - 2)
    dq_ds = (frappe["q"][i + 1] - frappe["q"][i]) / (g[i + 1] - g[i])
    return p, q, dq_ds * ds_dt, u >= 1.0


def gachette_r2(pygame, js, a):
    """R2 enfoncée (axe analogique au-delà de 0,5), ou barre d'espace dans la fenêtre."""
    if js is not None and a.axe_r2 < js.get_numaxes() and js.get_axis(a.axe_r2) > 0.5:
        return True
    if pygame.display.get_init() and pygame.display.get_surface():
        return bool(pygame.key.get_pressed()[pygame.K_SPACE])
    return False


def bouton_quitter(js, a):
    return js is not None and a.quitter < js.get_numbuttons() and bool(js.get_button(a.quitter))


class Affichage:
    """Fenêtre pygame : zone utile, terrain, bras, pointe et cible, à 30 images/s."""
    S, OX, OY = 3.0, 360, 520          # 3 pixels par mm ; origine (milieu des moteurs) en bas au centre

    def __init__(self, pygame):
        self.pg = pygame
        self.ecran = pygame.display.set_mode((720, 700))
        pygame.display.set_caption("MOTKIN-BENCH : pilotage temps réel")
        self.police = pygame.font.SysFont("consolas,dejavusansmono,monospace", 16)
        self.fond = pygame.Surface((720, 700))
        self.fond.fill((24, 30, 40))
        for px in range(0, 720, 2):     # zone utile calculée une seule fois
            for py in range(0, 700, 2):
                x, y = self.monde(px, py)
                if zone_utile(x, y):
                    self.fond.fill((40, 90, 150), (px, py, 2, 2))
        g, d, h = self.ecran_pt((-DEMI_LARGEUR, Y_BORD)), self.ecran_pt((DEMI_LARGEUR, Y_BORD)), self.ecran_pt((0, 0.17))
        pygame.draw.lines(self.fond, (200, 200, 200), False, [(g[0], h[1]), g, d, (d[0], h[1])], 2)

    def monde(self, px, py):
        return (px - self.OX) / self.S / 1000, (self.OY - py) / self.S / 1000

    def ecran_pt(self, p):
        return int(self.OX + p[0] * 1000 * self.S), int(self.OY - p[1] * 1000 * self.S)

    def dessiner(self, q, cible, actif, texte, but=None):
        pg, e = self.pg, self.ecran
        e.blit(self.fond, (0, 0))
        if but is not None:
            pg.draw.circle(e, (255, 120, 120), self.ecran_pt(but), 7, 2)
        m1, m2 = (-D / 2, 0.0), (D / 2, 0.0)
        e1 = (m1[0] + L1 * math.sin(q[0]), L1 * math.cos(q[0]))
        e2 = (m2[0] + L1 * math.sin(q[1]), L1 * math.cos(q[1]))
        p = pointe(q)
        for m, c, col in ((m1, e1, (255, 107, 44)), (m2, e2, (31, 155, 255))):
            pg.draw.line(e, col, self.ecran_pt(m), self.ecran_pt(c), 9)
            if p is not None:
                pg.draw.line(e, col, self.ecran_pt(c), self.ecran_pt(p), 6)
            pg.draw.rect(e, (10, 10, 10), (*[v - 12 for v in self.ecran_pt(m)], 24, 24))
            pg.draw.circle(e, (240, 240, 240), self.ecran_pt(c), 6)
        if p is not None:
            pg.draw.circle(e, (255, 204, 31), self.ecran_pt(p), int(R_RAQUETTE * 1000 * self.S))
        if cible is not None and actif:
            cx, cy = self.ecran_pt(cible)
            pg.draw.line(e, (255, 255, 255), (cx - 8, cy - 8), (cx + 8, cy + 8), 2)
            pg.draw.line(e, (255, 255, 255), (cx - 8, cy + 8), (cx + 8, cy - 8), 2)
        for i, ligne in enumerate(texte):
            e.blit(self.police.render(ligne, True, (235, 235, 235)), (12, 10 + 20 * i))
        pg.display.flip()


# ----------------------------------------------------------- modes
def mode_libre(a):
    """Moteurs à couple nul : on bouge le bras à la main et on lit la position calculée."""
    with ouvrir_robot(a) as robot:
        robot.initialize()
        print("Moteurs libres. Place la pointe sur un repère mesuré à la règle. Ctrl+C pour quitter.\n")
        try:
            while True:
                for m in (robot.m0, robot.m1):
                    m.set(q=m.q, v=0.0, kp=0.0, kd=0.0, iff=0.0)
                robot.update()
                q = (robot.m0.q, robot.m1.q)
                p = pointe(q)
                pos = "hors modèle (vérifie l1, l2, d et le zéro des encodeurs)" if p is None else \
                    f"x = {p[0]*1000:6.1f} mm  y = {p[1]*1000:6.1f} mm  {'DANS la zone' if zone_utile(*p) else 'hors zone'}"
                sys.stdout.write(f"\rq0 = {math.degrees(q[0]):7.1f}°  q1 = {math.degrees(q[1]):7.1f}°   {pos}        ")
                sys.stdout.flush()
                time.sleep(0.02)
        except KeyboardInterrupt:
            print()


def mode_manette(a):
    pygame, js = ouvrir_manette(False if a.simulation else not a.clavier)
    ecran = None if a.sans_fenetre else Affichage(pygame)
    periode = 1.0 / a.frequence
    calc, retards, perdus = [], [], 0
    cible = q_cible = None
    v_cible = np.zeros(2)
    actif = None
    raison_arret = ""
    pause_jusqua, message = 0.0, ""
    frappe, r2_avant = None, False
    if a.frappe == "directe":
        but_frappe = None                         # calculé à chaque appui, au x de la raquette
        print(f"R2 (ou espace) : frappe DIRECTE, droit devant depuis la position actuelle, "
              f"à {a.vitesse_frappe*1000:.0f} mm/s max.")
    else:
        but_frappe = sommet()
        print(f"R2 (ou espace) : poussée vers l'avant jusqu'à ({but_frappe[0]*1000:.0f} ; {but_frappe[1]*1000:.1f}) mm "
              f"à {a.vitesse_frappe*1000:.0f} mm/s max.")
    print(f"{a.frequence:.0f} Hz, kp = {a.kp}, kd = {a.kd}, vitesse max {a.vitesse_max*1000:.0f} mm/s.")
    print("Les moteurs prennent la main dès que la pointe est dans la zone.")
    print("Stick gauche (ou flèches / ZQSD dans la fenêtre). Start, fermeture de la fenêtre ou Ctrl+C pour arrêter.\n")

    with ouvrir_robot(a) as robot:
        robot.initialize()
        t0 = prochain = t_aff = t_img = time.perf_counter()
        try:
            while True:
                debut = time.perf_counter()
                pygame.event.pump()
                if ecran is not None and pygame.event.peek(pygame.QUIT):
                    break
                if bouton_quitter(js, a):
                    break
                sx, sy = lire(pygame, js, a, debut - t0)
                r2 = gachette_r2(pygame, js, a)
                appui_r2, r2_avant = r2 and not r2_avant, r2
                q_mes = np.array([robot.m0.q, robot.m1.q])
                p_mes = pointe(q_mes)

                if actif is None and debut >= pause_jusqua:  # prise en main automatique, depuis la position actuelle
                    MODE["coudes"] = None if p_mes is None else mode_coudes(q_mes, p_mes)
                    if p_mes is not None and admissible(p_mes, q_mes) is not None:
                        cible, q_cible, actif = np.array(p_mes), q_mes.copy(), debut
                        v_cible[:] = 0
                        message = ""
                    else:
                        message = "Pointe hors zone : ramène-la à la main dans la zone bleue"

                if actif is not None:
                    if appui_r2 and frappe is None and a.frappe == "directe":
                        frappe, but = but_frappe_directe(cible, q_cible, a.vitesse_frappe, a.vitesse_moteur_max)
                        if frappe is None:
                            message = "Frappe impossible depuis ici (déjà au bord avant de la zone)"
                        else:
                            but_frappe = but
                            frappe["t0"] = debut
                    elif appui_r2 and frappe is None and np.linalg.norm(but_frappe - cible) > 0.002:
                        frappe = preparer_frappe(cible, q_cible, but_frappe, a.vitesse_frappe, a.vitesse_moteur_max)
                        if frappe is None:
                            message = "Poussée impossible depuis ici (trajet hors zone)"
                        else:
                            frappe["t0"] = debut
                    if frappe is not None:
                        cible, q_cible, v_cible, fini = etat_frappe(frappe, debut)
                        v_cible = v_cible.copy()
                        if fini:
                            frappe = None
                            v_cible[:] = 0
                    else:
                        voulu = cible + np.array([sx, sy]) * a.vitesse_max * periode
                        for essai in (voulu, (voulu[0], cible[1]), (cible[0], voulu[1])):  # glisse le long des bords
                            q_new = admissible(essai, q_cible)
                            if q_new is not None:
                                v_cible += 0.3 * ((q_new - q_cible) / periode - v_cible)
                                cible, q_cible = np.array(essai, dtype=float), q_new
                                break
                        else:
                            v_cible[:] = 0
                    if np.max(np.abs(q_cible - q_mes)) > 0.6:
                        frappe = None
                        if p_mes is not None and admissible(p_mes, q_mes) is not None:
                            cible, q_cible, v_cible = np.array(p_mes), q_mes.copy(), np.zeros(2)
                            message = "Le bras ne suit pas : consigne ramenée sur sa position"
                        else:
                            actif, pause_jusqua = None, debut + 1.0
                            message = "Le bras ne suit pas et sort de la zone : moteurs libérés 1 s"
                if actif is not None:
                    rampe = min(1.0, (debut - actif) / 0.5)  # gains montés en 0,5 s
                    for m, q, v in zip((robot.m0, robot.m1), q_cible, v_cible):
                        m.set(q=float(q), v=float(v), kp=a.kp * rampe, kd=a.kd, iff=0.0)
                else:
                    for m, q in zip((robot.m0, robot.m1), q_mes):
                        m.set(q=float(q), v=0.0, kp=0.0, kd=0.0, iff=0.0)
                robot.update()

                fin = time.perf_counter()
                calc.append((fin - debut) * 1000)
                retards.append((debut - prochain) * 1000)
                if ecran is not None and fin - t_img > 1 / 30:
                    t_img = fin
                    pos = "--" if p_mes is None else f"x {p_mes[0]*1000:6.1f}  y {p_mes[1]*1000:6.1f} mm"
                    ecran.dessiner(q_mes, cible, actif is not None, but=but_frappe, texte=[
                        ("ACTIF" if actif else "LIBRE : place la pointe dans la zone bleue") + ("   [simulation]" if a.simulation else ""),
                        f"pointe {pos}",
                        f"Iq demandé {getattr(robot.m0, 'i_target', 0.0):+.2f} / {getattr(robot.m1, 'i_target', 0.0):+.2f} A   mesuré {robot.m0.i:+.2f} / {robot.m1.i:+.2f} A",
                        message or ("POUSSÉE R2" if frappe else ""),
                        f"calcul {statistics.fmean(calc[-200:]):.2f} ms   retard max {max(retards[-200:]):.1f} ms   perdus {perdus}",
                    ])
                prochain += periode
                attente = prochain - time.perf_counter()
                if attente > 0:
                    time.sleep(attente)
                elif attente < -periode:
                    perdus += 1
                    prochain = time.perf_counter()
                if fin - t_aff > 0.5:
                    t_aff = fin
                    pos = "--" if p_mes is None else f"{p_mes[0]*1000:6.1f},{p_mes[1]*1000:6.1f}"
                    sys.stdout.write(f"\r{'ACTIF' if actif else 'libre'}  pointe {pos} mm  "
                                     f"Iq demandé {getattr(robot.m0, 'i_target', 0.0):+.2f}/{getattr(robot.m1, 'i_target', 0.0):+.2f} A  "
                                     f"mesuré {robot.m0.i:+.2f}/{robot.m1.i:+.2f} A  perdus {perdus}  {message:<50}")
                    sys.stdout.flush()
        except KeyboardInterrupt:
            pass
        finally:
            for m in (robot.m0, robot.m1):
                m.set(kp=0.0, kd=0.0, iff=0.0)
            robot.update()
            pygame.quit()

    if raison_arret:
        print("\n" + raison_arret)
    if calc:
        c, r = np.array(calc), np.array(retards)
        print(f"\n\nBilan sur {len(c)} périodes de {periode*1000:.1f} ms : calcul moyen {c.mean():.2f} ms "
              f"(max {c.max():.2f}), retard 99 % < {np.percentile(r, 99):.2f} ms (max {r.max():.2f}), ticks perdus : {perdus}")


def mode_diagnostic(a):
    """Petit échelon de 0,15 rad sur chaque moteur, l'un après l'autre, pour voir si la carte pousse."""
    with ouvrir_robot(a) as robot:
        robot.initialize()
        print(f"Drapeaux de la carte : {getattr(robot, 'state', {}).get('flags', '?')} (3 = les deux moteurs prêts)")
        q0 = np.array([robot.m0.q, robot.m1.q])
        print(f"Angles de départ : q0 = {math.degrees(q0[0]):.1f}°, q1 = {math.degrees(q0[1]):.1f}°")
        print("Chaque moteur va tourner de 0,15 rad (8,6°) puis revenir. Garde les mains loin des bras.\n")
        for k, nom in ((0, "m0 (gauche)"), (1, "m1 (droite)")):
            for decalage in (0.15, 0.0):
                cible = q0.copy()
                cible[k] += decalage
                t0 = time.perf_counter()
                while time.perf_counter() - t0 < 1.0:
                    for m, q in zip((robot.m0, robot.m1), cible):
                        m.set(q=float(q), v=0.0, kp=a.kp, kd=a.kd, iff=0.0)
                    robot.update()
                    time.sleep(0.005)
                m = (robot.m0, robot.m1)[k]
                print(f"{nom} cible {math.degrees(cible[k]):7.1f}°  mesuré {math.degrees(m.q):7.1f}°  "
                      f"Iq demandé {getattr(m, 'i_target', 0.0):+.2f} A  mesuré {m.i:+.2f} A")
        for m in (robot.m0, robot.m1):
            m.set(kp=0.0, kd=0.0, iff=0.0)
        robot.update()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--test-manette", action="store_true")
    p.add_argument("--simulation", action="store_true")
    p.add_argument("--libre", action="store_true", help="moteurs libres, affiche la position (vérification)")
    p.add_argument("--diagnostic", action="store_true", help="petit mouvement de chaque moteur pour tester la carte")
    p.add_argument("--port", default=None, help="ex. COM5 (sinon détection automatique)")
    p.add_argument("--frequence", type=float, default=200.0)
    p.add_argument("--kp", type=float, default=6.0, help="A/rad (le dépôt utilise 12)")
    p.add_argument("--kd", type=float, default=0.2, help="A.s/rad (le dépôt utilise 0.3)")
    p.add_argument("--vitesse-max", type=float, default=0.10, help="m/s")
    p.add_argument("--axe-x", type=int, default=0)
    p.add_argument("--axe-y", type=int, default=1)
    p.add_argument("--inverser-y", action="store_true")
    p.add_argument("--clavier", action="store_true", help="robot réel piloté au clavier, sans manette")
    p.add_argument("--sans-fenetre", action="store_true", help="pas de fenêtre graphique")
    p.add_argument("--quitter", type=int, default=7, help="numéro du bouton (Start sur manette Xbox)")
    p.add_argument("--axe-r2", type=int, default=5, help="numéro de l'axe de la gâchette R2 (voir --test-manette)")
    p.add_argument("--frappe", choices=["directe", "centre"], default="directe",
                   help="directe : droit devant depuis la position actuelle ; centre : vers le point avant du milieu")
    p.add_argument("--vitesse-frappe", type=float, default=0.30, help="vitesse max de la pointe pendant la poussée R2 (m/s)")
    p.add_argument("--vitesse-moteur-max", type=float, default=8.0, help="vitesse max des moteurs pendant la poussée (rad/s)")
    a = p.parse_args()
    if a.test_manette:
        test_manette()
    elif a.libre:
        mode_libre(a)
    elif a.diagnostic:
        mode_diagnostic(a)
    else:
        mode_manette(a)


if __name__ == "__main__":
    main()