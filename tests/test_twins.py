import importlib.util
import json
import os
import unittest
from pathlib import Path

import numpy as np

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "double-crab"
spec = importlib.util.spec_from_file_location("replay_twins", EXAMPLE / "replay_twins.py")
twins = importlib.util.module_from_spec(spec)
spec.loader.exec_module(twins)


class DoubleCrabTests(unittest.TestCase):
    def test_recording_contract(self):
        take = json.loads((EXAMPLE / "take.json").read_text(encoding="utf-8"))
        self.assertEqual(len(set(take["joint_order"])), 44)
        self.assertEqual(take["seed"], 3051)
        with np.load(EXAMPLE / "commands.npz", allow_pickle=False) as commands:
            self.assertEqual(commands["targets"].shape, (1365, 44))
            self.assertEqual(commands["qpos"].shape, (51,))
            self.assertEqual(commands["heat"].shape, (44,))
            self.assertTrue(np.isfinite(commands["targets"]).all())
        self.assertEqual(take["steps_per_target"], 10)

    @unittest.skipUnless(os.environ.get("JUMPER_MODEL"), "Set JUMPER_MODEL to the pinned upstream XML")
    def test_walk_and_both_roll_directions(self):
        take = json.loads((EXAMPLE / "take.json").read_text(encoding="utf-8"))
        result = twins.replay(Path(os.environ["JUMPER_MODEL"]))
        self.assertEqual(result["warnings"], 0)
        self.assertEqual(result["duration_s"], 13.65)
        self.assertEqual(len(result["stages"]), 5)
        for actual, expected in zip(result["stages"], take["stages"], strict=True):
            key = expected["measure"]
            self.assertEqual(actual["name"], expected["name"])
            self.assertAlmostEqual(actual[key], expected["reference"],
                                   delta=.005 if key == "progress_m" else 2.)
