from __future__ import annotations

import unittest
from pathlib import Path

from Slicing.cnc_workstation.server import CadToolpathPlanner, WorkpieceStore


class CadOperationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        path = Path("Slicing/StepRobotFrames/Adapter.stl")
        store = WorkpieceStore()
        cls.asset = store.import_file(path.name, path.read_bytes())

    def test_all_machining_strategies_generate(self) -> None:
        for operation in (
            "carving_3d",
            "surface_milling",
            "clearing",
            "contour",
            "drilling",
        ):
            with self.subTest(operation=operation):
                poses, _warnings, collision = CadToolpathPlanner(self.asset).generate(
                    "machining",
                    operation,
                    32,
                    4,
                    6.0,
                )
                self.assertGreaterEqual(len(poses), 2)
                self.assertIsNone(collision)

    def test_all_welding_strategies_generate_collision_free(self) -> None:
        for operation in ("seam_line", "seam_curve", "seam_contour"):
            with self.subTest(operation=operation):
                poses, _warnings, collision = CadToolpathPlanner(self.asset).generate(
                    "welding",
                    operation,
                    32,
                    4,
                    6.0,
                    3.0,
                    2.0,
                )
                self.assertGreaterEqual(len(poses), 2)
                self.assertTrue(collision["collision_free"])
                self.assertGreaterEqual(collision["minimum_tool_clearance_mm"], 3.0)


if __name__ == "__main__":
    unittest.main()
