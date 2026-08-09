from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import trimesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.IFSelect import IFSelect_ReturnStatus
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer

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

    def test_low_density_rounded_stl_keeps_requested_pose_count(self) -> None:
        mesh = trimesh.creation.icosphere(subdivisions=2, radius=30.0)
        asset = WorkpieceStore().import_file(
            "rounded.STL",
            mesh.export(file_type="stl"),
        )

        planner = CadToolpathPlanner(asset)
        poses, _warnings, collision = planner.generate(
            "machining",
            "carving_3d",
            8,
            2,
            6.0,
        )

        self.assertEqual(len(poses), 8)
        self.assertIsNone(collision)
        self.assertTrue(planner.mesh.is_watertight)
        self.assertLess(planner.surface_distances([[0.0, 0.0, 0.0]])[0], 0.0)

    def test_step_import_and_low_density_compute_path(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "rounded.step"
            writer = STEPControl_Writer()
            transfer_status = writer.Transfer(
                BRepPrimAPI_MakeCylinder(30.0, 30.0).Shape(),
                STEPControl_AsIs,
            )
            self.assertEqual(
                transfer_status,
                IFSelect_ReturnStatus.IFSelect_RetDone,
            )
            self.assertEqual(
                writer.Write(str(path)),
                IFSelect_ReturnStatus.IFSelect_RetDone,
            )
            asset = WorkpieceStore().import_file(path.name, path.read_bytes())

        planner = CadToolpathPlanner(asset)
        poses, _warnings, collision = planner.generate(
            "machining",
            "carving_3d",
            8,
            2,
            6.0,
        )

        self.assertEqual(len(poses), 8)
        self.assertGreater(len(asset.vertices_mm), 0)
        self.assertGreater(len(asset.faces), 0)
        self.assertIsNone(collision)
        self.assertTrue(planner.mesh.is_watertight)
        self.assertLess(planner.surface_distances([[0.0, 0.0, 0.0]])[0], 0.0)

    def test_all_welding_strategies_generate_collision_free(self) -> None:
        for operation in ("seam_line", "seam_curve", "seam_contour"):
            with self.subTest(operation=operation):
                poses, _warnings, collision = CadToolpathPlanner(self.asset).generate(
                    "welding",
                    operation,
                    32,
                    4,
                    float("nan") if operation == "seam_line" else 6.0,
                    3.0,
                    2.0,
                )
                self.assertGreaterEqual(len(poses), 2)
                self.assertTrue(collision["collision_free"])
                self.assertGreaterEqual(collision["minimum_tool_clearance_mm"], 3.0)


if __name__ == "__main__":
    unittest.main()
