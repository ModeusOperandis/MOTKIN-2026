"""Étape 1 : zone atteignable du cinq-barres, par balayage d'une grille.

Lancer depuis la racine du dépôt :  python -m mes_essais.zone_atteignable
Principe : pour chaque point (x, y) d'une grille, on demande à ik() du dépôt
si le point est atteignable. S'il ne l'est pas, ik() lève une ValueError.
"""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from kinematics import ik

L1, L2, D = 0.06, 0.10, 0.10  # mètres : bras moteur, avant-bras, entraxe des moteurs

# Grille de points : 2 mm de pas, de -200 à 200 mm en x, de -50 à 200 mm en y
xs = np.linspace(-0.20, 0.20, 201)
ys = np.linspace(-0.05, 0.20, 126)
X, Y = np.meshgrid(xs, ys)
atteignable = np.zeros(X.shape, dtype=bool)

for i in range(X.shape[0]):
    for j in range(X.shape[1]):
        try:
            ik(X[i, j], Y[i, j], L1, L2, D)
            atteignable[i, j] = True
        except ValueError:
            pass

pas = (xs[1] - xs[0]) * (ys[1] - ys[0])
print(f"{atteignable.sum()} points atteignables sur {atteignable.size}")
print(f"Surface atteignable : {atteignable.sum() * pas * 1e4:.0f} cm²")
print(f"x de {X[atteignable].min()*1000:.0f} à {X[atteignable].max()*1000:.0f} mm, "
      f"y de {Y[atteignable].min()*1000:.0f} à {Y[atteignable].max()*1000:.0f} mm")


def peindre(ax, masque, couleur, alpha=1.0):
    """Colorie exactement les cases True de la grille (pas d'interpolation)."""
    from matplotlib.colors import ListedColormap
    ax.pcolormesh(X * 1000, Y * 1000, np.where(masque, 1.0, np.nan),
                  cmap=ListedColormap([couleur]), alpha=alpha, shading="nearest")

fig, ax = plt.subplots(figsize=(7, 5))
peindre(ax, atteignable, "#9cc9f5")
ax.plot([-D / 2 * 1000, D / 2 * 1000], [0, 0], "ks", label="moteurs")
ax.set(xlabel="x (mm)", ylabel="y (mm)", aspect="equal",
       title="Zone atteignable (ik, branche upper) : l1 = 60, l2 = 100, d = 100 mm")
ax.grid(alpha=0.3)
ax.legend()
fig.savefig(Path(__file__).with_suffix(".png"), dpi=130, bbox_inches="tight")
plt.show()
