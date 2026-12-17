
import numpy as np

# ============================================================
# CAMERA
# ============================================================

CAMERA_INDEX = 0
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 90


# ============================================================
# TERRAIN DIMENSIONS (m)
# ============================================================

L = 0.384
l = 0.164

# Image apres homographie
WIDTH = 640
HEIGHT = round(WIDTH * l / L)


# ============================================================
# DETECTION HSV
# ============================================================

LOWER_GREEN = np.array([35, 100, 50])
UPPER_GREEN = np.array([90, 255, 255])

KERNEL = np.ones((5, 5), np.uint8)

MIN_AREA = 50
MIN_CIRCULARITY = 0.65


# ============================================================
# KALMAN
# ============================================================

SIGMA_MESURE = 0.002
SIGMA_ACCELERATION = 2.0
SIGMA_VITESSE_INITIALE = 0.5

MAX_PREDICTION_TIME = 0.3


# ============================================================
# OPTIONS DU PROGRAMME
# ============================================================

ENABLE_VISUALISATION = True
ENABLE_GRAPH = True
ENABLE_CSV = True
ENABLE_UDP = True

ENABLE_FPS = True
ENABLE_TIMING = True


# ============================================================
# GRAPHES
# ============================================================

GRAPH_DURATION = 5
GRAPH_FPS = 20


# ============================================================
# ENREGISTREMENT EXPERIMENTAL
# ============================================================

# ENABLE_CSV is defined in OPTIONS


# ============================================================
# COMMUNICATION UDP
# ============================================================

UDP_IP = "130.120.122.95"
UDP_PORT = 5005
