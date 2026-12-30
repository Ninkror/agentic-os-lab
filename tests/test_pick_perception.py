"""App perception distinguishes absent, rejected and out-of-workspace targets."""

import itertools
import struct
import tempfile
import unittest
from pathlib import Path

from agentic.app_support.color_blocks import detect


class PerceptionTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / "points.bin"
        self.model = {
            "base_frame": "kinematics_base",
            "workspace_m": [[0.1, 0.35], [-0.18, 0.18], [0.015, 0.3]],
        }

    def artifact(self, path):
        self.assertEqual(path, str(self.path))
        return self.path

    def block(self, origin=(0.22, -0.01, 0.04), count=8, step=0.002, rgb=(200, 20, 20)):
        return [
            (*(origin[i] + offset[i] * step for i in range(3)), *rgb)
            for offset in itertools.product(range(count), repeat=3)
        ]

    def detect(self, points):
        self.path.write_bytes(b"".join(struct.pack("<fffBBB", *p) for p in points))
        cloud = {
            "points_path": str(self.path),
            "point_count": len(points),
            "format": "xyzrgb_f32_u8_le",
            "frame_id": "kinematics_base",
            "artifact_id": "recorded",
            "acquired_at": 1.0,
            "physical_pulses": {},
            "simulated": True,
        }
        return detect(cloud, self, "red", 200)

    def config(self):
        return dict(
            color_min_saturation=0.35,
            color_min_value=0.19,
            voxel_m=0.008,
            block_min_size_m=0.005,
            block_max_size_m=0.085,
        )

    def test_detection_does_not_duplicate_robot_workspace_gate(self):
        result = self.detect(self.block((0.22, -0.01, -0.015)))
        self.assertEqual(result[0]["points"], 512)
        self.assertLess(result[0]["position_m"][2], 0.015)

    def test_multiple_objects_are_returned_for_app_reachability_selection(self):
        self.assertEqual(
            len(self.detect(self.block() + self.block((0.5, -0.01, 0.04)))), 2
        )

    def test_wrong_color_is_absent(self):
        self.assertEqual(self.detect(self.block(rgb=(20, 200, 20))), [])
