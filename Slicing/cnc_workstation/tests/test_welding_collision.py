from __future__ import annotations

import unittest
from pathlib import Path

import numpy as np
import trimesh

from Slicing.cnc_workstation.server import (
    CadToolpathPlanner,
    WeldingCollisionError,
    WorkpieceMesh,
)


class WeldingCollisionPlannerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        path = Path("Slicing/StepRobotFrames/Adapter.stl")
        mesh = trimesh.load(path, force="mesh")
        vertices = np.asarray(mesh.vertices, dtype=float)
        minimum = np.min(vertices, axis=0)
        maximum = np.max(vertices, axis=0)
        cls.asset = WorkpieceMesh(
            asset_id="adapter-test",
            filename=path.name,
            vertices_mm=vertices - (minimum + maximum) * 0.5,
            faces=np.asarray(mesh.faces, dtype=int),
            size_mm=maximum - minimum,
        )

    def test_unsafe_center_seam_is_rejected(self) -> None:
        planner = CadToolpathPlanner(self.asset)
        center_samples = planner.linear_seam(32, 0.5)

        with self.assertRaises(WeldingCollisionError):
            planner.collision_safe_welding_frames(center_samples, 3.0, 2.0)

    def test_projected_seam_is_relocated_and_collision_free(self) -> None:
        poses, warnings, collision = CadToolpathPlanner(self.asset).generate(
            "welding",
            "seam_line",
            12,
            3,
            6.0,
            3.0,
            2.0,
        )

        self.assertGreaterEqual(len(poses), 20)
        self.assertTrue(collision["collision_free"])
        self.assertGreaterEqual(collision["minimum_tool_clearance_mm"], 3.0)
        self.assertGreaterEqual(collision["minimum_tcp_clearance_mm"], -0.05)
        self.assertNotEqual(collision["seam_offset_fraction"], 0.5)
        self.assertTrue(any("shifted" in warning for warning in warnings))


if __name__ == "__main__":
    unittest.main()
