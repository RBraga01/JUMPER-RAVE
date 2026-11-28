import json
import os
import tempfile
import unittest
from pathlib import Path

import numpy as np

from jumper_rave.replay import DATA, load_stage, motor_step, replay


class MotorTests(unittest.TestCase):
    def test_limits_follow_temperature_and_speed(self):
        speed = np.array([0., 0., 45., 64.])
        heat = np.array([0., 1., 0., 0.])
        torque = motor_step(np.full(4, 10.), np.zeros(4), speed, heat, 10., 0., .001)
        self.assertAlmostEqual(torque[0], 1.7464)
        self.assertAlmostEqual(torque[1], 1.2)
        self.assertGreater(torque[2], 0.)
        self.assertLess(torque[2], torque[0])
        self.assertEqual(torque[3], 0.)
        self.assertGreater(heat[0], 0.)

    def test_motor_brakes_in_both_directions(self):
        speed = np.array([10., -10.])
        torque = motor_step(np.zeros(2), np.zeros(2), speed, np.zeros(2), 10., 1., .001)
        np.testing.assert_allclose(torque, [-1.7464, 1.7464])


class TakeTests(unittest.TestCase):
    def test_command_contract(self):
        order = [f"{limb}_J{j}_joint"
                 for limb in ("LF", "RF", "LM", "RM", "LR", "RR")
                 for j in range(5 if limb in ("LF", "RF") else 3)]
        with DATA.joinpath("jump.csv").open("r", encoding="ascii") as file:
            self.assertEqual(file.readline().strip().split(","), order)
            commands = np.loadtxt(file, delimiter=",")
        self.assertEqual(commands.shape, (448, 22))
        self.assertTrue(np.isfinite(commands).all())
        config = json.loads(DATA.joinpath("take.json").read_text(encoding="utf-8"))
        self.assertEqual(config["steps_per_command"], 5)
        self.assertEqual(len(config["heat"]), len(order))

    def test_model_digest(self):
        config = json.loads(DATA.joinpath("take.json").read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory() as folder:
            model = Path(folder) / "jumper.xml"
            model.write_text("<mujoco/>", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "upstream commit"):
                load_stage(model, config, [])

    @unittest.skipUnless(os.environ.get("JUMPER_MODEL"), "Set JUMPER_MODEL to the reference XML")
    def test_native_jump(self):
        result = replay(Path(os.environ["JUMPER_MODEL"]))
        self.assertAlmostEqual(result["duration_s"], 2.24)
        self.assertAlmostEqual(result["flight_s"], .339, delta=.003)
        self.assertAlmostEqual(result["com_rise_m"], .114368, delta=.002)
        self.assertEqual(result["landing_supports"], 6)
        self.assertEqual(result["warnings"], 0)
