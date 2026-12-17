"""Étape 2 : zone atteignable par la FORMULE (inégalité triangulaire), comparée à ik().

Lancer depuis la racine du dépôt :  python -m mes_essais.zone_formule

Formule : un point P = (x, y) est atteignable par le côté i si le triangle
moteur Mi -> coude Ei -> pointe P peut exister, c'est-à-dire si
        |l2 - l1|  <=  ri = distance(Mi, P)  <=  l1 + l2
Il faut que ce soit vrai pour les DEUX côtés à la fois.
"""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle

from kinematics import ik

L1, L2, D = 0.06, 0.10, 0.10
M1, M2 = np.array([-D / 2, 0.0]), np.array([D / 2, 0.0])
RMIN, RMAX = abs(L2 - L1), L1 + L2  # 40 mm et 160 mm

xs = np.linspace(-0.20, 0.20, 201)
ys = np.linspace(-0.05, 0.20, 126)
X, Y = np.meshgrid(xs, ys)

# --- 1. Distances de chaque point aux deux moteurs (Pythagore)
r1 = np.hypot(X - M1[0], Y - M1[1])  # sqrt((x + d/2)^2 + y^2)
r2 = np.hypot(X - M2[0], Y - M2[1])  # sqrt((x - d/2)^2 + y^2)

# --- 2. Chaque côté donne un anneau, la zone est leur intersection
anneau1 = (r1 >= RMIN) & (r1 <= RMAX)
anneau2 = (r2 >= RMIN) & (r2 <= RMAX)
formule = anneau1 & anneau2

# --- 3. Même grille avec ik() du dépôt (étape 1), pour comparer
avec_ik = np.zeros(X.shape, dtype=bool)
for i in range(X.shape[0]):
    for j in range(X.shape[1]):
        try:
            ik(X[i, j], Y[i, j], L1, L2, D)
            avec_ik[i, j] = True
        except ValueError:
            pass

seulement_formule = formule & ~avec_ik
seulement_ik = avec_ik & ~formule
print(f"Formule : {formule.sum()} points | ik() : {avec_ik.sum()} points")
print(f"Atteignables selon la formule mais refusés par ik() : {seulement_formule.sum()}")
print(f"Acceptés par ik() mais pas par la formule : {seulement_ik.sum()}")
print(f"Portée max devant (x = 0) : y = sqrt(160² - 50²) = {np.sqrt(RMAX**2 - (D/2)**2)*1000:.1f} mm")


def peindre(ax, masque, couleur, alpha=1.0):
    """Colorie exactement les cases True de la grille (pas d'interpolation)."""
    from matplotlib.colors import ListedColormap
    ax.pcolormesh(X * 1000, Y * 1000, np.where(masque, 1.0, np.nan),
                  cmap=ListedColormap([couleur]), alpha=alpha, shading="nearest")

# --- Figure en 4 panneaux
mm = 1000
fig, axs = plt.subplots(2, 2, figsize=(12, 8.5))


def decor(ax, titre):
    ax.plot(*np.array([M1, M2]).T * mm, "ks")
    ax.annotate("M1", M1 * mm, xytext=(-14, -14), textcoords="offset points")
    ax.annotate("M2", M2 * mm, xytext=(6, -14), textcoords="offset points")
    ax.set(xlim=(-200, 200), ylim=(-50, 200), aspect="equal", title=titre, xlabel="x (mm)", ylabel="y (mm)")
    ax.grid(alpha=0.3)


ax = axs[0, 0]
peindre(ax, anneau1, "#ff6b2c", 0.35)
peindre(ax, anneau2, "#1f9bff", 0.35)
for M, c in ((M1, "#ff6b2c"), (M2, "#1f9bff")):
    for r in (RMIN, RMAX):
        ax.add_patch(Circle(M * mm, r * mm, fill=False, ec=c, lw=1.2))
decor(ax, "1. Un anneau par moteur : 40 mm ≤ r ≤ 160 mm")

ax = axs[0, 1]
peindre(ax, formule, "#7a5cc4", 0.6)
decor(ax, "2. Formule : intersection des deux anneaux")

ax = axs[1, 0]
peindre(ax, avec_ik, "#9cc9f5")
peindre(ax, seulement_formule, "#e0302b")
ax.plot([], [], "s", color="#9cc9f5", label="ik() accepte")
ax.plot([], [], "s", color="#e0302b", label="formule oui, ik() non")
ax.legend(loc="upper right", fontsize=8)
decor(ax, "3. Comparaison avec ik() (branche upper)")

# 4. Construction géométrique pour un point exemple
ax = axs[1, 1]
P = np.array([0.0, 0.12])
for M, c in ((M1, "#ff6b2c"), (M2, "#1f9bff")):
    ax.add_patch(Circle(M * mm, L1 * mm, fill=False, ec=c, ls="--"))   # coude à l1 du moteur
    ax.add_patch(Circle(P * mm, L2 * mm, fill=False, ec="0.5", ls=":"))  # coude à l2 de la pointe
    d = np.linalg.norm(P - M)
    a = (L1**2 - L2**2 + d**2) / (2 * d)              # distance M -> pied de la corde
    h = np.sqrt(L1**2 - a**2)                          # demi-corde
    u = (P - M) / d
    base = M + a * u
    for s in (1, -1):
        E = base + s * h * np.array([-u[1], u[0]])
        ax.plot(*np.array([M, E, P]).T * mm, "-o", color=c, alpha=1 if s == (1 if M[0] < 0 else -1) else 0.35)
    ax.annotate(f"r = {d*mm:.0f} mm", ((M + P) / 2) * mm, color=c, fontsize=9)
ax.plot(*P * mm, "k*", ms=12)
ax.annotate("P (0 ; 120)", P * mm, xytext=(8, 6), textcoords="offset points")
decor(ax, "4. Exemple P = (0 ; 120 mm) : 2 coudes possibles par côté")
ax.set(xlim=(-130, 130), ylim=(-30, 200))

fig.tight_layout()
fig.savefig(Path(__file__).with_suffix(".png"), dpi=110, bbox_inches="tight")
plt.show()
