from __future__ import annotations

import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from Slicing.cnc_workstation.server import CncRobotSimulation, WorkpieceStore, robot_sim


class _FakeSurfacePath:
    def __init__(self, frames: list[np.ndarray]) -> None:
        self.frames = frames
        self.points = np.asarray([frame[:3, 3] for frame in frames], dtype=float)

    def target_frames(self) -> list[np.ndarray]:
        return [frame.copy() for frame in self.frames]


class _FakeRobotModel:
    def __init__(self, home_deg: list[float], process_deg: list[list[float]]) -> None:
        self.home_q = np.radians(np.asarray(home_deg, dtype=float))
        self.process_q = [np.radians(np.asarray(values, dtype=float)) for values in process_deg]

    def frame_links(self) -> list:
        return []

    def solve_ik_path(self, _targets, _cancel_check=None) -> list[np.ndarray]:
        return [q.copy() for q in self.process_q]

    def tcp_frame_mm(self, q: np.ndarray) -> np.ndarray:
        frame = np.eye(4)
        frame[:3, 3] = np.degrees(q[:3])
        return frame

    def visual_links(self) -> list:
        return []

    def generated_visual_meshes(self) -> list:
        return []


class HomePositionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.simulation = CncRobotSimulation(WorkpieceStore())

    def test_home_requires_six_finite_values_inside_urdf_limits(self) -> None:
        accepted = self.simulation.validate_home_joints(
            [10.0, -100.0, 80.0, 20.0, -30.0, 240.0]
        )
        np.testing.assert_allclose(
            accepted,
            [10.0, -100.0, 80.0, 20.0, -30.0, 240.0],
        )

        for invalid in (
            [0.0] * 5,
            [0.0, -90.0, 90.0, 0.0, 0.0, float("nan")],
            [[0.0, -90.0, 90.0, 0.0, 0.0, 0.0]],
        ):
            with self.subTest(invalid=invalid):
                with self.assertRaisesRegex(ValueError, "exactly six finite"):
                    self.simulation.validate_home_joints(invalid)

        with self.assertRaisesRegex(ValueError, "J2.*-190.*45"):
            self.simulation.validate_home_joints([0.0, 46.0, 90.0, 0.0, 0.0, 0.0])
        with self.assertRaisesRegex(ValueError, "J6.*-350.*350"):
            self.simulation.validate_home_joints([0.0, -90.0, 90.0, 0.0, 0.0, 351.0])

    def test_custom_home_is_request_scoped_and_default_does_not_leak(self) -> None:
        observed_homes: list[list[float]] = []

        def configured_solve(*_args) -> dict:
            observed_homes.append(
                [float(value) for value in np.degrees(self.simulation.robot_model.home_q)]
            )
            return {"ok": True}

        poses = [
            [900.0, 0.0, 220.0, 0.0, 0.0, 0.0],
            [910.0, 0.0, 220.0, 0.0, 0.0, 0.0],
        ]
        tcp = [300.0, 0.0, 0.0, 0.0, -90.0, 0.0]
        custom_home = [10.0, -100.0, 80.0, 20.0, -30.0, 240.0]

        with patch.object(self.simulation, "solve_configured", side_effect=configured_solve):
            custom_result = self.simulation.solve(
                poses,
                "metric",
                mode="machining",
                tcp_pose=tcp,
                home_joints=custom_home,
            )
            default_result = self.simulation.solve(
                poses,
                "metric",
                mode="machining",
                tcp_pose=tcp,
            )

        np.testing.assert_allclose(observed_homes[0], custom_home, atol=1e-10)
        np.testing.assert_allclose(observed_homes[1], robot_sim.ROBOT_HOME_Q_DEG, atol=1e-10)
        np.testing.assert_allclose(custom_result["home_joints_deg"], custom_home, atol=1e-10)
        np.testing.assert_allclose(
            default_result["home_joints_deg"],
            robot_sim.ROBOT_HOME_Q_DEG,
            atol=1e-10,
        )
        np.testing.assert_allclose(
            self.simulation.robot_model.home_q_deg,
            robot_sim.ROBOT_HOME_Q_DEG,
            atol=1e-10,
        )

    def test_custom_extended_axis_winding_is_selected_near_home(self) -> None:
        model = self.simulation.robot_model
        home = np.radians([0.0, -90.0, 90.0, 0.0, 0.0, 240.0])
        equivalent_wrapped = np.radians([0.0, -90.0, 90.0, 0.0, 0.0, -120.0])
        selected = model.closest_equivalent_joints(equivalent_wrapped, home)
        self.assertAlmostEqual(float(np.degrees(selected[5])), 240.0, places=10)
        limits = np.asarray(model.robot.qlim, dtype=float)
        self.assertTrue(np.all(selected >= limits[0] - 1e-12))
        self.assertTrue(np.all(selected <= limits[1] + 1e-12))

    def test_home_joint_sweep_checks_an_intermediate_collision_candidate(self) -> None:
        def arc_tcp_frame(q: np.ndarray) -> np.ndarray:
            frame = np.eye(4)
            angle = float(q[0])
            frame[:3, 3] = [100.0 * np.cos(angle), 100.0 * np.sin(angle), 0.0]
            return frame

        start = np.zeros(6)
        end = np.zeros(6)
        end[0] = np.pi
        with patch.object(
            self.simulation.robot_model,
            "tcp_frame_mm",
            side_effect=arc_tcp_frame,
        ):
            checked_q = self.simulation.densify_joint_playback([start, end])
            checked_points = np.asarray(
                [arc_tcp_frame(q)[:3, 3] for q in checked_q],
                dtype=float,
            )

        collision_point = np.array([0.0, 100.0, 0.0])
        endpoint_distances = np.linalg.norm(
            checked_points[[0, -1]] - collision_point,
            axis=1,
        )
        self.assertTrue(np.all(endpoint_distances > 100.0))
        self.assertLess(
            float(np.min(np.linalg.norm(checked_points - collision_point, axis=1))),
            1e-9,
        )

    def test_playback_is_home_process_home_and_figure_aligned(self) -> None:
        home_deg = [0.0, -90.0, 90.0, 0.0, 0.0, 240.0]
        process_deg = [
            [5.0, -85.0, 88.0, 3.0, -4.0, 230.0],
            [15.0, -75.0, 82.0, 8.0, -10.0, 210.0],
        ]
        target_a = np.eye(4)
        target_a[:3, 3] = [900.0, 0.0, 220.0]
        target_b = np.eye(4)
        target_b[:3, 3] = [920.0, 10.0, 225.0]
        simulator = robot_sim.RobotHtmlSimulator(
            _FakeRobotModel(home_deg, process_deg),
            Path("unused.html"),
            surface_path=_FakeSurfacePath([target_a, target_b]),
            animation_frames=5,
            home_transition_frames=3,
        )

        self.assertEqual(simulator.process_animation_frames, 5)
        self.assertEqual(simulator.animation_frames, 11)
        self.assertEqual(len(simulator.playback_q), 11)
        self.assertEqual(len(simulator.playback_target_frames), 11)
        self.assertEqual(len(simulator.playback_phases), 11)
        self.assertEqual(len(simulator.playback_process_indices), 11)
        self.assertEqual(simulator.playback_phases[0], "home_start")
        self.assertEqual(simulator.playback_phases[-1], "home_end")
        self.assertEqual(simulator.playback_phases.count("process"), 5)
        np.testing.assert_allclose(np.degrees(simulator.playback_q[0]), home_deg, atol=1e-10)
        np.testing.assert_allclose(np.degrees(simulator.playback_q[-1]), home_deg, atol=1e-10)
        self.assertAlmostEqual(float(np.degrees(simulator.playback_q[0][5])), 240.0, places=10)
        self.assertAlmostEqual(float(np.degrees(simulator.playback_q[-1][5])), 240.0, places=10)

        figure = simulator.figure()
        self.assertEqual(len(figure.frames), simulator.animation_frames)


if __name__ == "__main__":
    unittest.main()
