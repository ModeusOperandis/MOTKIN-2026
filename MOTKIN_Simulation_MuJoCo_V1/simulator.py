"""Moteur physique MuJoCo et interface Python pour les futurs contrôleurs."""
import numpy as np
from config import (
    DT, FIELD_LENGTH, FIELD_WIDTH, WALL_THICKNESS, BALL_RADIUS, BALL_MASS,
    PADDLE_RADIUS, PADDLE_EFFECTIVE_MASS, CONTACT_SOLREF,
)
from robot import Robot


def build_xml():
    hx, hy = FIELD_LENGTH / 2, FIELD_WIDTH / 2
    t = WALL_THICKNESS / 2
    z = 0.010
    walls = []
    for side in (-1, 1):
        walls.append(f'<geom name="wall_x_{side}" type="box" pos="{side*(hx+t)} 0 {z}" size="{t} {hy+2*t} {z}"/>')
        walls.append(f'<geom name="wall_y_{side}" type="box" pos="0 {side*(hy+t)} {z}" size="{hx} {t} {z}"/>')

    def body(name, radius, mass, ball=False):
        geom = (f'type="sphere" size="{radius}"' if ball else
                f'type="cylinder" size="{radius} 0.008"')
        color = "0.95 0.95 0.95 1" if ball else ("0.1 0.45 0.9 1" if name == "left" else "0.95 0.5 0.1 1")
        return f'''
        <body name="{name}" pos="0 0 {BALL_RADIUS}">
          <joint name="{name}_x" type="slide" axis="1 0 0"/>
          <joint name="{name}_y" type="slide" axis="0 1 0"/>
          <geom name="{name}_geom" {geom} mass="{mass}" rgba="{color}"/>
        </body>'''

    return f'''<mujoco model="motkin_planar">
    <compiler angle="radian"/>
    <option timestep="{DT}" gravity="0 0 0" iterations="50" solver="Newton"/>
    <default>
      <joint damping="0" frictionloss="0"/>
      <geom friction="0 0 0" condim="1" solref="{CONTACT_SOLREF}" solimp="0.95 0.99 0.001" margin="0"/>
    </default>
    <worldbody>
      <geom name="floor_visual" type="box" pos="0 0 -0.003" size="{hx} {hy} 0.003" contype="0" conaffinity="0" rgba="0.15 0.25 0.30 1"/>
      {" ".join(walls)}
      {body("ball", BALL_RADIUS, BALL_MASS, ball=True)}
      {body("left", PADDLE_RADIUS, PADDLE_EFFECTIVE_MASS)}
      {body("right", PADDLE_RADIUS, PADDLE_EFFECTIVE_MASS)}
    </worldbody>
    </mujoco>'''


class Simulation:
    def __init__(self):
        # Import tardif : les tests de géométrie restent possibles sans installation.
        import mujoco
        self.mj = mujoco
        self.model = mujoco.MjModel.from_xml_string(build_xml())
        self.data = mujoco.MjData(self.model)
        self.robots = {side: Robot(side) for side in ("left", "right")}
        self.addresses = {}
        for name in ("ball", "left", "right"):
            ids = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"{name}_{a}") for a in ("x", "y")]
            self.addresses[name] = (
                np.array([self.model.jnt_qposadr[i] for i in ids]),
                np.array([self.model.jnt_dofadr[i] for i in ids]),
            )
        self.reset()

    def _write(self, name, xy, v):
        pa, va = self.addresses[name]
        self.data.qpos[pa] = xy
        self.data.qvel[va] = v

    def reset(self):
        self.mj.mj_resetData(self.model, self.data)
        self._write("ball", (0, 0), (0, 0))
        for side, robot in self.robots.items():
            robot.reset()
            self._write(side, robot.position, (0, 0))
        self.mj.mj_forward(self.model, self.data)

    def launch_ball(self, vx=-0.5, vy=0.0):
        """Définit la vitesse de la bille; ne téléporte pas la bille."""
        _, va = self.addresses["ball"]
        self.data.qvel[va] = (float(vx), float(vy))

    def set_target(self, side, x, y):
        self.robots[side].set_target(x, y)

    def set_motor_angles(self, side, q1, q2):
        self.robots[side].set_motor_angles(q1, q2)

    def set_motor_velocities(self, side, dq1, dq2):
        self.robots[side].set_motor_velocities(dq1, dq2)

    def step(self, steps=1):
        for _ in range(steps):
            next_states = {}
            for side, robot in self.robots.items():
                old, new, velocity = robot.advance(DT)
                # Positions et vitesses explicites pour que MuJoCo calcule
                # l'impulsion avec la vitesse relative correcte.
                self._write(side, old, velocity)
                next_states[side] = (new, velocity)
            self.mj.mj_step(self.model, self.data)
            # Robot imposé : la réaction de la bille ne modifie pas sa consigne.
            for side, (new, velocity) in next_states.items():
                self._write(side, new, velocity)
        self.mj.mj_forward(self.model, self.data)

    def state(self):
        pa, va = self.addresses["ball"]
        return {
            "time_s": float(self.data.time),
            "ball": {"position_m": self.data.qpos[pa].tolist(),
                     "velocity_m_s": self.data.qvel[va].tolist()},
            "robots": {side: robot.state() for side, robot in self.robots.items()},
        }
