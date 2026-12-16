# MOTKIN-BENCH — prototype de simulation 2D
Ce prototype reprend le plan coté de la maquette et la cinématique originale du dépôt MOTKIN-BENCH (four arms / five-bar par robot). L'affichage 2D est réalisé avec Tkinter, et le moteur physique choisi est MuJoCo, appelé depuis Python.

## Démarrer sous Windows
1. Extraire entièrement le ZIP dans un dossier.
2. Installer Python 3.12 64 bits depuis https://www.python.org/ si nécessaire (Tkinter inclus dans l'installation Windows standard).
3. Double-cliquer sur `Lancer_Windows.bat`. La première exécution crée un environnement virtuel et installe MuJoCo et NumPy. Connexion Internet nécessaire.

Ou ouvrir VS Code dans le dossier extrait, Terminal PowerShell :

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe app.py
```

- Cliquer dans la moitié du terrain d'un robot et glisser pour déplacer son palet.
- Espace : lancer la bille dans un sens, puis dans l'autre à la pression suivante.
- P : pause/reprise.
- R : réinitialisation de la bille et des angles moteurs.
- T : activer/désactiver l'aspect atténué des bras (approximation visuelle de transparence en 2D).

## Dimensions et repères
Toutes les valeurs internes sont en SI (m, s, rad, kg).
- Maquette totale 640 × 180 mm.
- Terrain de jeu retenu 384 × 164 mm (dimensions interprétées à partir des cotes du plan ; limites intérieures exactes à confirmer).
- Axes moteurs aux abscisses globales -240 et +240 mm, ordonnées ±50 mm.
- Bras L1 = 60 mm, L2 = 100 mm, écart moteur 100 mm.
- Diamètres de bille et de palets : 10 mm provisoires. R10,5 sur le plan est une cote de la jonction dont le rapport avec le palet réel reste à vérifier.
- Masse de bille 4,1 g indicative pour une sphère en acier de 10 mm, non mesurée.
- Origine au centre du terrain ; x vers la droite, y vers le haut. Les coordonnées locales correspondent exactement à la bibliothèque cinématique originale : x à droite, y vers l'avant du robot, angles positifs dans le sens horaire depuis le nord local.
- Positions initiales des palets : (-120, 0) et (+120, 0) mm ; angles locaux calculés par IK, environ (-25,075°, +25,075°) pour chacun. Positions initiales physiques à confirmer.

## Ce qui est simulé
- Bille dynamique dans le plan horizontal (deux articulations prismatiques, aucune rotation).
- Chocs MuJoCo avec parois et palets cylindriques mobiles ; frottements nuls.
- Bras cinématiques : les quatre longueurs restent constantes, les deux extrémités se rejoignent sur le palet. Le code retient la solution IK à coudes ouverts, évite des configurations singulières et limite vitesse et position.
- Le palet est imposé à chaque pas de 1 ms et doté d'une masse numérique élevée pour approximativement ne pas réagir au choc. **Ce n'est pas la dynamique mécanique ou électrique des moteurs.** Un choc produit une impulsion sur la bille ; les angles des robots ne sont pas modifiés par le choc.
- Les paramètres numériques de contact ne correspondent pas encore à un coefficient de restitution mesuré.
- Les pièces STL et le modèle URDF complet ne sont pas importés dans cette première vue 2D. Les dimensions et le code cinématique originaux sont réutilisés ; les STL restent utiles pour une version 3D.

## Interface Python
Exemple d'appel dans un programme externe sur la même machine :
```python
from simulator import Simulation
sim = Simulation()
sim.set_target("left", -0.12, 0.02)  # m
sim.launch_ball(-0.5, 0.0)            # m/s
sim.step(100)                        # simulation de 100 ms
print(sim.state())
```

- `set_target(side, x, y)` : position du palet dans le repère du terrain (m).
- `set_motor_angles(side, q1, q2)` : consigne d'angles locaux (rad), valide pour la branche ouverte.
- `set_motor_velocities(side, dq1, dq2)` : consigne de vitesse locale (rad/s), limitée par la géométrie.
- `state()` : dictionnaire positions, vitesses, angles, vitesses moteurs et vitesse jacobienne, en SI.
- `reset()` : remise à zéro.
- Le couple moteur n'est pas une entrée supportée dans ce prototype. Pour la commande réelle en couple, il faudra modéliser les inerties des bras et la fermeture mécanique dans MuJoCo.

Pour utiliser un code de contrôle tout en gardant la fenêtre :
```powershell
.\.venv\Scripts\python.exe app.py --controller controller_example.py
```
Le fichier Python doit proposer une fonction `update(sim, state)`, appelée pendant la simulation. L'exemple suit l'ordonnée de la bille ; il ne constitue pas un algorithme de jeu final. Appuyer sur Espace pour mettre la bille en mouvement.

### Vérifications
```powershell
.\.venv\Scripts\python.exe -m unittest -v
```
Cinq tests de géométrie/commande/XML ont passé dans l'environnement de développement. Deux tests de physique (rebond et choc) sont fournis, mais n'ont pas pu être exécutés car MuJoCo n'était pas installable dans cet environnement. Vérifier également l'ouverture de l'interface sur Windows avant adoption.

## Fichiers
- `config.py` : constantes et hypothèses (mètres, secondes).
- `robot.py` : limites et cinématique.
- `simulator.py` : génération MJCF et physique.
- `app.py` : interface graphique.
- `controller_example.py` : exemple d'intégration.
- `kinematics/` : fonctions reprises du dépôt d'origine, licence dans LICENSE_MOTKIN.txt.
- `test_simulation.py` : vérifications.
