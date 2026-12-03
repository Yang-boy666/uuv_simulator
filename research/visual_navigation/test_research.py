"""Regression checks for evaluation honesty and camera/scene invariants."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
from scipy.spatial.transform import Rotation
import evaluate
from frontend import rgb, Frontend
from sensor_msgs.msg import Image
from make_worlds import digest_physics
import xml.etree.ElementTree as ET


class ResearchTests(unittest.TestCase):
    def trajectory(self, scale=1.0, gap=False):
        t = np.arange(0, 5, 0.1)
        q = np.tile([0, 0, 0, 1], (len(t), 1))
        gt = np.column_stack([t, t, np.zeros((len(t), 2)), q])
        rotation = Rotation.from_euler("z", 0.7)
        p = rotation.inv().apply(gt[:, 1:4] * scale) + [4, 2, 1]
        e = np.column_stack([t, p, np.tile(rotation.inv().as_quat(), (len(t), 1))])
        if gap:
            e = e[(t < 1) | (t > 3)]
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "run.json").write_text(
                json.dumps({"dataset": "fixture", "method": "raw"})
            )
            np.savetxt(
                root / "vio.csv",
                e,
                delimiter=",",
                header="t,x,y,z,qx,qy,qz,qw",
                comments="",
            )
            with patch.object(evaluate, "truth", return_value=gt):
                return evaluate.evaluate(root)[0]

    def test_alignment_removes_only_initial_rigid_transform(self):
        self.assertLess(self.trajectory()["ate_rmse_m"], 1e-10)
        self.assertGreater(self.trajectory(scale=1.1)["ate_rmse_m"], 0.2)

    def test_missing_middle_not_interpolated_into_success(self):
        row = self.trajectory(gap=True)
        self.assertLess(row["coverage"], 0.65)
        self.assertEqual(row["status"], "partial")

    def test_row_padding_and_bgr_header_independent(self):
        m = Image()
        m.width = 2
        m.height = 1
        m.step = 8
        m.encoding = "bgr8"
        m.data = bytes([1, 2, 3, 4, 5, 6, 99, 99])
        np.testing.assert_array_equal(rgb(m), [[[3, 2, 1], [6, 5, 4]]])

    def test_all_appearance_profiles_keep_collision_physics(self):
        roots = [
            ET.parse(p).getroot() for p in Path(__file__).parent.glob("worlds/*.sdf")
        ]
        self.assertGreaterEqual(len(roots), 4)
        self.assertEqual(len({digest_physics(r) for r in roots}), 1)

    def test_online_and_cached_selector_have_identical_history(self):
        cached = Frontend(mobileie=False)
        online = Frontend(mobileie=False)
        rng = np.random.default_rng(17)
        image = rng.integers(0, 40, (400, 640, 3), dtype=np.uint8)
        for index in range(10):
            left = np.roll(image, index, axis=1)
            pair = [left, np.roll(left, -12, axis=1)]
            outputs, quality, _ = cached.all_methods(pair)
            actual, selected = online.process_adaptive(pair)
            self.assertEqual(selected, quality["adaptive"]["selected"])
            for a, b in zip(actual, outputs["adaptive"]):
                np.testing.assert_array_equal(a, b)


if __name__ == "__main__":
    unittest.main()
