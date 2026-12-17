from motkin_pcb import MotorUsbController

from mes_essais.aller_vers import aller_vers

with MotorUsbController(port="COM9", timeout_ms=20) as robot:
    robot.initialize()

    aller_vers(robot, 0.0, 0.10)       # x = 0 mm,   y = 100 mm
    aller_vers(robot, -0.04, 0.08)     # x = -40 mm, y = 80 mm
    aller_vers(robot, 0.04, 0.08)      # x = 40 mm,  y = 80 mm
    aller_vers(robot, 0.0, 0.10)       # retour au repos