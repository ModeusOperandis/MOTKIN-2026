"""Robot idéal commandé en position/vitesse, cinématique du dépôt MOTKIN."""
import math
import numpy as np
from kinematics import fk, ik, jacobian, elbow_positions
from config import (
    GEOMETRY, L1, D, MOTOR_X, FIELD_LENGTH, FIELD_WIDTH, PADDLE_RADIUS,
    INITIAL_LOCAL_TARGET, MAX_PADDLE_SPEED, MAX_MOTOR_SPEED,
)


def angular_difference(a, b):
    return (np.asarray(a) - np.asarray(b) + np.pi) % (2 * np.pi) - np.pi


class Robot:
    def __init__(self, side):
        if side not in ("left", "right"):
            raise ValueError("side must be left or right")
        self.side = side
        self.sign = 1 if side == "left" else -1
        self.origin = np.array([-self.sign * MOTOR_X, 0.0])
        self.rotation = self.sign * np.array([[0.0, 1.0], [-1.0, 0.0]])
        self.reset()

    def local_to_world(self, point):
        return self.origin + self.rotation @ np.asarray(point)

    def world_to_local(self, point):
        return self.rotation.T @ (np.asarray(point) - self.origin)

    def reset(self):
        self.q = ik(*INITIAL_LOCAL_TARGET, *GEOMETRY)
        self.dq = np.zeros(2)
        self.velocity = np.zeros(2)
        self.mode = "xy"
        self.target = self.position.copy()
        self.angle_target = self.q.copy()
        self.angle_velocity = np.zeros(2)

    @property
    def position(self):
        return self.local_to_world(fk(*self.q, *GEOMETRY))

    def links(self):
        motors = np.array([[-D/2, 0.0], [D/2, 0.0]])
        elbows = elbow_positions(*self.q, L1, D)
        return (
            np.array([self.local_to_world(p) for p in motors]),
            np.array([self.local_to_world(p) for p in elbows]),
            self.position,
        )

    def _inside(self, xy):
        x, y = xy
        if not (abs(x) <= FIELD_LENGTH/2 - PADDLE_RADIUS + 1e-10
                and abs(y) <= FIELD_WIDTH/2 - PADDLE_RADIUS + 1e-10):
            return False
        return x * self.sign <= -PADDLE_RADIUS

    def _q_at(self, xy):
        xy = np.asarray(xy, dtype=float)
        if not self._inside(xy):
            raise ValueError("outside playing zone")
        q = ik(*self.world_to_local(xy), *GEOMETRY, elbows="open")
        j = jacobian(*q, *GEOMETRY)
        if not np.all(np.isfinite(j)) or np.linalg.cond(j) > 200:
            raise ValueError("near singular configuration")
        return q

    def _validate_q(self, q):
        if not np.all(np.isfinite(q)):
            return False
        try:
            xy = self.local_to_world(fk(*q, *GEOMETRY))
            open_q = self._q_at(xy)
            return np.linalg.norm(angular_difference(q, open_q)) < 1e-6
        except (ValueError, np.linalg.LinAlgError):
            return False

    def set_target(self, x, y):
        """Consigne globale monde, en mètres. Les limites sont imposées au pas suivant."""
        x, y = float(x), float(y)
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("nonfinite target")
        limit_x = FIELD_LENGTH/2 - PADDLE_RADIUS
        x = np.clip(x, -limit_x, -PADDLE_RADIUS) if self.side == "left" else np.clip(x, PADDLE_RADIUS, limit_x)
        y = np.clip(y, -FIELD_WIDTH/2 + PADDLE_RADIUS, FIELD_WIDTH/2 - PADDLE_RADIUS)
        self.mode, self.target = "xy", np.array([x, y])

    def set_motor_angles(self, q1, q2):
        q = np.array([q1, q2], dtype=float)
        if not self._validate_q(q):
            raise ValueError("angle target outside open assembly or playing zone")
        self.mode, self.angle_target = "q", q

    def set_motor_velocities(self, dq1, dq2):
        dq = np.array([dq1, dq2], dtype=float)
        if not np.all(np.isfinite(dq)):
            raise ValueError("nonfinite velocity")
        self.mode = "dq"
        self.angle_velocity = np.clip(dq, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED)

    def _try_xy(self, current, delta, dt):
        # Réduit le déplacement jusqu'à une configuration valide et continue.
        for n in range(12):
            try:
                q = self._q_at(current + delta / (2 ** n))
                if np.max(np.abs(angular_difference(q, self.q))) <= MAX_MOTOR_SPEED * dt + 1e-10:
                    return q
            except (ValueError, np.linalg.LinAlgError):
                pass
        return self.q.copy()

    def advance(self, dt):
        old_q = self.q.copy()
        old_pos = self.position
        if self.mode == "xy":
            delta = self.target - old_pos
            norm = np.linalg.norm(delta)
            if norm > MAX_PADDLE_SPEED * dt:
                delta *= MAX_PADDLE_SPEED * dt / norm
            if norm > 1e-12:
                self.q = self._try_xy(old_pos, delta, dt)
        else:
            delta = (angular_difference(self.angle_target, self.q) if self.mode == "q"
                     else self.angle_velocity * dt)
            delta = np.clip(delta, -MAX_MOTOR_SPEED * dt, MAX_MOTOR_SPEED * dt)
            for n in range(12):
                candidate = self.q + delta / (2 ** n)
                if self._validate_q(candidate):
                    next_pos = self.local_to_world(fk(*candidate, *GEOMETRY))
                    if np.linalg.norm(next_pos - old_pos) <= MAX_PADDLE_SPEED * dt + 1e-10:
                        self.q = candidate
                        break
        self.dq = angular_difference(self.q, old_q) / dt
        self.velocity = (self.position - old_pos) / dt
        return old_pos, self.position, self.velocity

    def state(self):
        return {
            "position_m": self.position.tolist(),
            "velocity_m_s": self.velocity.tolist(),
            "motor_angles_rad": self.q.tolist(),
            "motor_velocities_rad_s": self.dq.tolist(),
            "jacobian_velocity_m_s": (
                self.rotation @ jacobian(*self.q, *GEOMETRY) @ self.dq
            ).tolist(),
        }
