from __future__ import annotations

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

FINAL_SCRIPTS = Path(__file__).resolve().parents[1] / "scripts" / "final"
if str(FINAL_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(FINAL_SCRIPTS))

from compute_d405_handbase_calibration import residuals_for_x, transform_from_vec
from live_iphone_record3d_pose import IPhonePoseService, LatestPose, rigid_inverse


class IPhonePoseServiceTest(unittest.TestCase):
    def test_reset_uses_latest_pose_as_relative_origin(self) -> None:
        service = IPhonePoseService(SimpleNamespace())
        absolute = np.eye(4)
        absolute[:3, 3] = [0.2, -0.1, 0.4]
        service.latest = LatestPose(
            running=True,
            ready=True,
            frame_index=17,
            capture_time_monotonic=12.0,
            success=True,
            absolute_pose=absolute,
            relative_pose=absolute,
        )

        response = service.command({"cmd": "reset"})

        self.assertTrue(response["ok"])
        np.testing.assert_allclose(np.asarray(response["latest"]["relative_pose"]).reshape(4, 4), np.eye(4))
        self.assertEqual(response["latest"]["reference_frame_index"], 17)

    def test_existing_hand_eye_solver_recovers_iphone_extrinsic(self) -> None:
        expected = transform_from_vec(np.array([0.04, -0.03, 0.08, 0.2, -0.15, 0.1]), Rotation)
        hand_poses = []
        iphone_poses = []
        for index in range(1, 25):
            hand = transform_from_vec(
                np.array(
                    [
                        0.005 * index,
                        0.02 * np.sin(index * 0.3),
                        0.01 * np.cos(index * 0.2),
                        0.03 * index,
                        0.12 * np.sin(index * 0.17),
                        0.08 * np.cos(index * 0.23),
                    ]
                ),
                Rotation,
            )
            hand_poses.append(hand)
            iphone_poses.append(expected @ hand @ rigid_inverse(expected))

        result = least_squares(
            residuals_for_x,
            np.zeros(6),
            args=(iphone_poses, hand_poses, Rotation, 1.0, 0.1),
            max_nfev=1000,
        )
        recovered = transform_from_vec(result.x, Rotation)

        np.testing.assert_allclose(recovered, expected, atol=1e-5)


if __name__ == "__main__":
    unittest.main()
