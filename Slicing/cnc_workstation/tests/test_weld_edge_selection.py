from __future__ import annotations

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
import trimesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.IFSelect import IFSelect_ReturnStatus
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer

from Slicing.cnc_workstation.server import (
    CadToolpathPlanner,
    CncRobotSimulation,
    WORKSTATION_PLAYBACK_FRAMES,
    WorkpieceStore,
    frame_xyzabc,
    robot_sim,
    serialize_weld_edges,
    workpiece_preview_figure,
)


class RecordingWeldPlanner(CadToolpathPlanner):
    def collision_safe_welding_frames(self, samples, clearance_mm, standoff_mm):
        self.received_samples = samples
        frames = [
            self.surface_frame(point + normal * standoff_mm, normal)
            for point, normal in samples
        ]
        return frames, {
            "collision_free": True,
            "status": "clear",
            "minimum_tool_clearance_mm": float(clearance_mm),
        }


class WeldEdgeSelectionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        box = trimesh.creation.box(extents=[20.0, 30.0, 40.0])
        cls.box_asset = WorkpieceStore().import_file(
            "box.stl",
            box.export(file_type="stl"),
        )

    def test_stl_extracts_sharp_edges_without_triangle_diagonals(self) -> None:
        self.assertEqual(len(self.box_asset.weld_edges), 12)
        self.assertTrue(all(edge.kind == "sharp" for edge in self.box_asset.weld_edges))
        self.assertEqual(
            sorted(round(edge.length_mm, 6) for edge in self.box_asset.weld_edges),
            [20.0] * 4 + [30.0] * 4 + [40.0] * 4,
        )

    def test_mesh_edge_ids_are_stable_across_triangle_order(self) -> None:
        box = trimesh.creation.box(extents=[20.0, 30.0, 40.0])
        box.faces = box.faces[::-1]
        reordered = WorkpieceStore().import_file(
            "reordered-box.stl",
            box.export(file_type="stl"),
        )
        self.assertEqual(
            {edge.edge_id for edge in reordered.weld_edges},
            {edge.edge_id for edge in self.box_asset.weld_edges},
        )

    def test_open_stl_boundary_is_one_closed_contour(self) -> None:
        sheet = trimesh.Trimesh(
            vertices=[[-10, -10, 0], [10, -10, 0], [10, 10, 0], [-10, 10, 0]],
            faces=[[0, 1, 2], [0, 2, 3]],
            process=False,
        )
        asset = WorkpieceStore().import_file(
            "sheet.stl",
            sheet.export(file_type="stl"),
        )
        self.assertEqual(len(asset.weld_edges), 1)
        self.assertEqual(asset.weld_edges[0].kind, "boundary")
        self.assertTrue(asset.weld_edges[0].closed)
        self.assertAlmostEqual(asset.weld_edges[0].length_mm, 80.0)

    def test_smooth_stl_does_not_expose_tessellation_edges(self) -> None:
        sphere = trimesh.creation.icosphere(subdivisions=2, radius=30.0)
        asset = WorkpieceStore().import_file(
            "sphere.stl",
            sphere.export(file_type="stl"),
        )
        self.assertEqual(asset.weld_edges, ())

    def test_step_import_uses_true_topological_edges(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "cylinder.step"
            writer = STEPControl_Writer()
            self.assertEqual(
                writer.Transfer(
                    BRepPrimAPI_MakeCylinder(30.0, 30.0).Shape(),
                    STEPControl_AsIs,
                ),
                IFSelect_ReturnStatus.IFSelect_RetDone,
            )
            self.assertEqual(
                writer.Write(str(path)),
                IFSelect_ReturnStatus.IFSelect_RetDone,
            )
            asset = WorkpieceStore().import_file(path.name, path.read_bytes())

        self.assertEqual(len(asset.weld_edges), 3)
        self.assertTrue(all(edge.kind == "cad" for edge in asset.weld_edges))
        self.assertEqual(sum(edge.closed for edge in asset.weld_edges), 2)
        self.assertEqual(sum(not edge.closed for edge in asset.weld_edges), 1)
        self.assertTrue(
            all(
                np.max(np.abs(edge.points_mm), axis=0)[2] <= 15.0 + 1e-7
                for edge in asset.weld_edges
            )
        )

    def test_step_edge_normals_are_perpendicular_to_the_seam(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "box.step"
            writer = STEPControl_Writer()
            self.assertEqual(
                writer.Transfer(
                    BRepPrimAPI_MakeBox(20.0, 30.0, 40.0).Shape(),
                    STEPControl_AsIs,
                ),
                IFSelect_ReturnStatus.IFSelect_RetDone,
            )
            self.assertEqual(
                writer.Write(str(path)),
                IFSelect_ReturnStatus.IFSelect_RetDone,
            )
            asset = WorkpieceStore().import_file(path.name, path.read_bytes())

        self.assertEqual(len(asset.weld_edges), 12)
        for edge in asset.weld_edges:
            tangents = np.empty_like(edge.points_mm)
            tangents[0] = edge.points_mm[1] - edge.points_mm[0]
            tangents[-1] = edge.points_mm[-1] - edge.points_mm[-2]
            if len(edge.points_mm) > 2:
                tangents[1:-1] = edge.points_mm[2:] - edge.points_mm[:-2]
            tangents /= np.linalg.norm(tangents, axis=1)[:, None]
            np.testing.assert_allclose(
                np.sum(tangents * edge.normals, axis=1),
                0.0,
                atol=1e-9,
            )

    def test_selected_edge_is_resampled_without_relocation_and_can_reverse(self) -> None:
        edge = self.box_asset.weld_edges[0]
        planner = RecordingWeldPlanner(self.box_asset)
        frames, report, warnings = planner.welding_path(
            "seam_edge",
            9,
            3.0,
            0.0,
            edge.edge_id,
            False,
        )

        received_points = np.asarray([point for point, _normal in planner.received_samples])
        self.assertEqual(len(frames), 9)
        self.assertEqual(warnings, [])
        self.assertEqual(report["strategy"], "selected_edge")
        self.assertEqual(report["weld_edge_id"], edge.edge_id)
        np.testing.assert_allclose(received_points[0], edge.points_mm[0])
        np.testing.assert_allclose(received_points[-1], edge.points_mm[-1])
        # A box feature edge is a line, so every resampled surface point must
        # remain on the exact selected segment.
        direction = edge.points_mm[-1] - edge.points_mm[0]
        offsets = received_points - edge.points_mm[0]
        np.testing.assert_allclose(np.cross(offsets, direction), 0.0, atol=1e-10)

        _edge, reversed_samples = planner.selected_weld_edge_samples(
            edge.edge_id,
            9,
            True,
        )
        reversed_points = np.asarray([point for point, _normal in reversed_samples])
        np.testing.assert_allclose(reversed_points, received_points[::-1])

    def test_selected_edge_id_is_required_and_validated(self) -> None:
        planner = CadToolpathPlanner(self.box_asset)
        with self.assertRaisesRegex(ValueError, "Select a workpiece edge"):
            planner.selected_weld_edge_samples(None, 8)
        with self.assertRaisesRegex(ValueError, "not available"):
            planner.selected_weld_edge_samples("edge-does-not-exist", 8)

    def test_selected_edge_completes_robot_ik_and_playback_collision_check(self) -> None:
        store = WorkpieceStore()
        box = trimesh.creation.box(extents=[120.0, 100.0, 20.0])
        asset = store.import_file("reachable-box.stl", box.export(file_type="stl"))
        edge = next(
            candidate
            for candidate in asset.weld_edges
            if candidate.length_mm > 119.0
            and np.allclose(candidate.points_mm[:, 2], 10.0)
        )
        local_poses, _warnings, planned_collision = CadToolpathPlanner(asset).generate(
            "welding",
            "seam_edge",
            32,
            1,
            1.0,
            3.0,
            2.0,
            edge.edge_id,
            False,
        )
        workpiece_pose = [950.0, 0.0, 220.0, 0.0, 0.0, 0.0]
        workpiece_frame = robot_sim.xyzabc_frame_mm(np.asarray(workpiece_pose))
        world_poses = [
            frame_xyzabc(
                workpiece_frame
                @ robot_sim.xyzabc_frame_mm(np.asarray(pose, dtype=float))
            )
            for pose in local_poses
        ]
        simulation = CncRobotSimulation(store)
        result = simulation.solve(
            world_poses,
            "metric",
            320.0,
            {
                "visible": True,
                "pose": workpiece_pose,
                "size": [140.0, 120.0, 40.0],
                "assetId": asset.asset_id,
            },
            "welding",
            [451.850464, 0.0, -85.514587, 0.0, -24.0, 0.0],
            True,
            3.0,
            [0.0, -90.0, 90.0, 0.0, 0.0, 240.0],
        )

        self.assertEqual(len(result["frames"]), len(local_poses))
        np.testing.assert_allclose(
            result["home_joints_deg"],
            [0.0, -90.0, 90.0, 0.0, 0.0, 240.0],
            atol=1e-9,
        )
        self.assertEqual(planned_collision["strategy"], "selected_edge")
        self.assertEqual(result["collision"]["status"], "clear")
        self.assertGreaterEqual(result["collision"]["minimum_tool_clearance_mm"], 3.0)
        self.assertGreater(
            result["collision"]["checked_frames"],
            WORKSTATION_PLAYBACK_FRAMES + 2 * robot_sim.HOME_TRANSITION_FRAMES,
        )
        self.assertLess(result["metrics"]["max_tcp_error_mm"], 0.01)
        self.assertEqual(
            result["metrics"]["animation_frames"],
            WORKSTATION_PLAYBACK_FRAMES + 2 * robot_sim.HOME_TRANSITION_FRAMES,
        )
        self.assertEqual(
            len(result["figure"]["frames"]),
            WORKSTATION_PLAYBACK_FRAMES + 2 * robot_sim.HOME_TRANSITION_FRAMES,
        )
        self.assertEqual(len(result["playback_frames"]), len(result["figure"]["frames"]))
        self.assertEqual(result["playback_frames"][0]["phase"], "home_start")
        self.assertEqual(result["playback_frames"][-1]["phase"], "home_end")
        self.assertFalse(result["playback_frames"][0]["process_active"])
        self.assertFalse(result["playback_frames"][-1]["process_active"])
        self.assertEqual(
            sum(frame["process_active"] for frame in result["playback_frames"]),
            WORKSTATION_PLAYBACK_FRAMES,
        )
        np.testing.assert_allclose(
            result["playback_frames"][0]["q_deg"],
            [0.0, -90.0, 90.0, 0.0, 0.0, 240.0],
            atol=1e-9,
        )
        np.testing.assert_allclose(
            result["playback_frames"][-1]["q_deg"],
            [0.0, -90.0, 90.0, 0.0, 0.0, 240.0],
            atol=1e-9,
        )
        playback_q = np.radians(
            np.asarray([frame["q_deg"] for frame in result["playback_frames"]])
        )
        q_limits = np.asarray(simulation.robot_model.robot.qlim)
        self.assertTrue(np.all(playback_q >= q_limits[0] - 1e-9))
        self.assertTrue(np.all(playback_q <= q_limits[1] + 1e-9))

    def test_ik_candidate_does_not_launch_unbounded_random_searches(self) -> None:
        model = CncRobotSimulation(WorkpieceStore()).robot_model
        target = model.robot.fkine(
            model.home_q,
            end=robot_sim.IK_END_LINK,
        ).A
        with patch.object(
            model.robot,
            "ikine_LM",
            wraps=model.robot.ikine_LM,
        ) as solve:
            model.solve_ik_candidate(target, model.home_q, model.home_q)

        options = solve.call_args.kwargs
        self.assertEqual(options["ilimit"], 100)
        self.assertEqual(options["slimit"], 1)
        self.assertEqual(options["tol"], 1e-6)

    def test_concurrent_robot_solve_is_rejected_instead_of_queued(self) -> None:
        simulation = CncRobotSimulation(WorkpieceStore())
        self.assertTrue(simulation.solve_lock.acquire(blocking=False))
        try:
            with self.assertRaisesRegex(RuntimeError, "still finishing"):
                simulation.solve(
                    [
                        [900.0, 0.0, 220.0, 0.0, 0.0, 0.0],
                        [910.0, 0.0, 220.0, 0.0, 0.0, 0.0],
                    ],
                    "metric",
                    mode="machining",
                    tcp_pose=[300.0, 0.0, 0.0, 0.0, -90.0, 0.0],
                )
        finally:
            simulation.solve_lock.release()

    def test_upload_edge_and_preview_payload_shapes(self) -> None:
        serialized = serialize_weld_edges(self.box_asset)
        self.assertEqual(len(serialized), 12)
        self.assertEqual(self.box_asset.weld_edge_count_total, 12)
        self.assertEqual(
            set(serialized[0]),
            {"id", "label", "kind", "kindLabel", "lengthMm", "closed", "pointsMm"},
        )
        preview = workpiece_preview_figure(self.box_asset)
        self.assertTrue(preview["workpieceLocalCoordinates"])
        self.assertEqual(preview["data"][0]["type"], "mesh3d")
        self.assertEqual(len(preview["data"][0]["i"]), len(self.box_asset.faces))


if __name__ == "__main__":
    unittest.main()
