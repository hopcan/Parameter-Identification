"""Offline checks for the default RS commands, without importing any motor driver."""

from pathlib import Path
import unittest

import numpy as np


PLANS = (Path(__file__).resolve().parents[1] / "Dynamic-Parameter-Identification"
         / "result" / "generate_traj")


class TestRSCollection(unittest.TestCase):
    def test_collection_files(self):
        for split, count in (("train", 3082), ("val", 1390)):
            with self.subTest(split=split):
                path = PLANS / f"rs_{split}_traj.csv"
                csv = np.loadtxt(path, delimiter=",", skiprows=1)
                self.assertEqual(csv.shape, (count, 7))
                np.testing.assert_allclose(csv[:, 0], np.arange(count) * .02, atol=1e-12)
                np.testing.assert_array_equal(csv[[0, -1], 1:], np.zeros((2, 6)))
                self.assertLess(np.abs(np.diff(csv[:, 1:], axis=0)).max(), .08)
                with np.load(path.with_suffix(".npz")) as plan:
                    np.testing.assert_allclose(plan["time"], csv[:, 0], atol=1e-12)
                    np.testing.assert_allclose(plan["q_des"], csv[:, 1:], rtol=0, atol=5.1e-9)
                    np.testing.assert_array_equal(plan["qpos"], plan["q_des"])
                    self.assertAlmostEqual(float(plan["duration"]), csv[-1, 0])

    def test_train_detour(self):
        with np.load(PLANS / "rs_train_traj.npz") as plan:
            self.assertEqual(int(plan["n_segments"]), 5)
            np.testing.assert_allclose(plan["fourier_segments"],
                                       [[4, 12], [14.5, 22.5], [25, 33], [38, 46], [48.5, 56.5]])
            q, v, a = (plan[key] for key in ("q_des", "qd_des", "qdd_des"))
            for field, sign in ((q, 1), (v, -1), (a, 1)):
                np.testing.assert_allclose(field[1650:1776], sign * field[1125:1251][::-1],
                                           atol=1e-12)
            np.testing.assert_allclose(q[[1650, 1775, 1900]], plan["centers"][[2, 1, 3]])
            for field in (v, a):
                np.testing.assert_allclose(field[[1650, 1775, 1900]], 0, atol=1e-12)
            np.testing.assert_allclose(np.gradient(q, .02, axis=0), v, atol=.001)
            np.testing.assert_allclose(np.gradient(v, .02, axis=0), a, atol=.08)
