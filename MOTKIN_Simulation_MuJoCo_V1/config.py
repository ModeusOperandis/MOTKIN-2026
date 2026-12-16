"""Paramètres du plan de la maquette. Toutes les longueurs sont en mètres."""
L1, L2, D = 0.060, 0.100, 0.100
GEOMETRY = (L1, L2, D)
TOTAL_LENGTH, TOTAL_WIDTH = 0.640, 0.180
FIELD_LENGTH, FIELD_WIDTH = 0.384, 0.164
MOTOR_X = 0.240
BALL_RADIUS, PADDLE_RADIUS = 0.005, 0.005
# Masse indicative d'une bille acier de 10 mm, non mesurée.
BALL_MASS = 0.0041
# Masse numérique pour approximer des palets imposés. Pas une masse réelle.
PADDLE_EFFECTIVE_MASS = 0.05
DT = 0.0001
MAX_PADDLE_SPEED = 0.60  # m/s, provisoire
MAX_MOTOR_SPEED = 12.0   # rad/s, provisoire
INITIAL_LOCAL_TARGET = (0.0, 0.120)
WALL_THICKNESS = 0.004
CONTACT_SOLREF = "0.004 0.25"  # amortissement provisoire, pas un coefficient de restitution exact
