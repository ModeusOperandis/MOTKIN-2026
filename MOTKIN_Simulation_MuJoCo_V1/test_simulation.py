import importlib.util
import unittest
import xml.etree.ElementTree as ET
import numpy as np
from config import GEOMETRY, DT
from robot import Robot
from simulator import build_xml, Simulation
from kinematics import fk

class TestGeometry(unittest.TestCase):
    def test_initial_positions(self):
        np.testing.assert_allclose(Robot("left").position, [-0.12,0], atol=1e-10)
        np.testing.assert_allclose(Robot("right").position, [0.12,0], atol=1e-10)

    def test_arm_lengths(self):
        for side in ("left","right"):
            r=Robot(side)
            motors,elbows,tip=r.links()
            np.testing.assert_allclose(np.linalg.norm(elbows-motors,axis=1),GEOMETRY[0])
            np.testing.assert_allclose(np.linalg.norm(elbows-tip,axis=1),GEOMETRY[1])

    def test_move_and_limits(self):
        r=Robot("left")
        r.set_target(-0.15,0.04)
        for _ in range(250): r.advance(DT)
        np.testing.assert_allclose(r.position,[-0.15,0.04],atol=1e-4)
        r.set_target(0.5,1.0)
        for _ in range(300): r.advance(DT)
        self.assertTrue(r._inside(r.position))
        self.assertTrue(r._validate_q(r.q))

    def test_motor_commands(self):
        r=Robot("right")
        q=r.q.copy()
        r.set_motor_velocities(0.1,-0.1)
        for _ in range(50): r.advance(DT)
        self.assertGreater(np.linalg.norm(r.q-q),1e-5)
        r.set_motor_angles(*q)
        for _ in range(50): r.advance(DT)
        np.testing.assert_allclose(r.q,q,atol=1e-6)

    def test_xml_structure(self):
        root=ET.fromstring(build_xml())
        self.assertEqual(root.tag,"mujoco")
        self.assertEqual(len(root.findall(".//body")),3)
        self.assertEqual(len(root.findall(".//body/joint")),6)

@unittest.skipUnless(importlib.util.find_spec("mujoco"),"MuJoCo non installé")
class TestPhysics(unittest.TestCase):
    def test_wall_rebound(self):
        s=Simulation()
        s.launch_ball(0,0.5)
        s.step(200)
        self.assertLess(s.state()["ball"]["velocity_m_s"][1],0)

    def test_paddle_impact(self):
        s=Simulation()
        s.set_target("left",-0.09,0)
        # Collision à partir d'une bille placée près de l'organe terminal.
        s._write("ball",(-0.10,0),(0,0))
        s.step(60)
        self.assertGreater(s.state()["ball"]["velocity_m_s"][0],0)

if __name__=="__main__":
    unittest.main()
