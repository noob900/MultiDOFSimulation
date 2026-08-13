from __future__ import annotations

import json
import mimetypes
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from string import Template
from urllib.parse import unquote, urlparse

import numpy as np
import plotly.graph_objects as go
import plotly.io as pio
import pyvista as pv
import roboticstoolbox as rtb
import trimesh
from spatialmath import SE3


PACKAGE_DIR = Path(__file__).resolve().parent
SLICING_DIR = PACKAGE_DIR.parent
OUTPUT_DIR = SLICING_DIR / "outputs"
ROBOT_URDF = (
    SLICING_DIR
    / "robot_models"
    / "kuka_experimental"
    / "kuka_kr10_support"
    / "urdf"
    / "kr10r1100sixx_welding_torch.urdf"
)
HTML_OUTPUT = OUTPUT_DIR / "Robot6DOFPathplanning.html"
CLICK_READOUT_SCRIPT = PACKAGE_DIR / "Robot6DOFPathplanning_click_readout.js"
WORKOBJECT_STL = SLICING_DIR / "assets" / "workpieces" / "Ramp.stl"
AUTO_OPEN_HTML = True
LIVE_SERVER_HOST = "127.0.0.1"
LIVE_SERVER_PORT = 8765
LIVE_RECOMPUTE_SEED_FACE = 14

WCS_XYZABC = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
ROBOT_HOME_Q_DEG = (0.0, -90.0, 90.0, 0.0, 0.0, 0.0)
ROBOT_TARGET_Q_DEG = (35.0, -65.0, 70.0, 25.0, 45.0, -30.0)

MESH_REDUCTION = 0.82
ANIMATION_FPS = 60
ANIMATION_DURATION_S = 5.0
ANIMATION_FRAMES = int(ANIMATION_FPS * ANIMATION_DURATION_S)
ANIMATION_FRAME_MS = round(1000 / ANIMATION_FPS)
HOME_TRANSITION_FRAMES = 15
MM_PER_METER = 1000.0
METER_PER_MM = 0.001
STL_UNITS_TO_MM = 1.0
WORKOBJECT_XYZABC = np.array([620.0, 0.0, 100, 0.0, 0.0, 0], dtype=float)
SURFACE_NORMAL_ANGLE_DEG = 20.0
SURFACE_LINE_SPACING_MM = 25.0
SURFACE_POINT_SPACING_MM = 15
FLANGE_LINK = "flange"
TOOL_MOUNT_LINK = "tool0"
TOOL_LINK = "fronius_mtb500i"
END_EFFECTOR_LINK = "welding_tcp"
IK_END_LINK = FLANGE_LINK
TORCH_WIRE_AXIS_FROM_TOOL_MOUNT_DEG = -54.0
TORCH_ANGLE_FROM_SURFACE_NORMAL_DEG = 60.0
TCP_XYZABC_FROM_TOOL_MOUNT = np.array(
    [
        85.514587,
        0.0,
        451.850464,
        0.0,
        TORCH_WIRE_AXIS_FROM_TOOL_MOUNT_DEG - TORCH_ANGLE_FROM_SURFACE_NORMAL_DEG,
        0.0,
    ],
    dtype=float,
)
TCP_XYZABC_FROM_PATH = np.zeros(6, dtype=float)
WORLD_UP_AXIS = np.array([0.0, 0.0, 1.0], dtype=float)
ROBOT_BASE_ORIGIN_MM = np.zeros(3, dtype=float)
TOOL_STANDOFF_MM = 100.0
MAX_IK_FRAMES = 35

WCS_FRAME_LENGTH_MM = 220.0
WORKOBJECT_FRAME_LENGTH_MM = 200
ROBOT_FRAME_LENGTH_MM = 70.0
FLANGE_FRAME_LENGTH_MM = 45
TCP_FRAME_LENGTH_MM = 45.0
PATH_FRAME_LENGTH_MM = 20
PATH_FRAME_DISPLAY_STEP = 5
FRAME_AXIS_LINE_WIDTH = 2
FRAME_AXIS_MARKER_SIZE = 2

IK_FRONT_J1_LIMIT_DEG = 100.0
IK_BASE_SIDE_PENALTY = 20.0
IK_CONTINUITY_PENALTY = 0.03
IK_HOME_POSTURE_PENALTY = 0.005
IK_RECOVERY_ERROR_MM = 20.0
# ``solve_ik`` already tries a deterministic set of normal and recovery seeds.
# Letting each of those candidates launch another 100 random searches made a
# difficult target expand into tens of thousands of LM solves and could keep
# the workstation busy for minutes.  Keep every candidate bounded and let the
# outer seed policy choose the best result.
IK_CANDIDATE_ITERATION_LIMIT = 100
IK_CANDIDATE_SEARCH_LIMIT = 1
IK_CANDIDATE_TOLERANCE = 1e-6
IK_RECOVERY_SEEDS_DEG = (
    (0.0, -30.0, 120.0, 0.0, 170.0, 0.0),
    (0.0, 60.0, -60.0, 0.0, -90.0, 0.0),
    (0.0, 90.0, 90.0, 0.0, 0.0, 0.0),
    (0.0, 90.0, -120.0, 0.0, -60.0, 0.0),
)


def xyzabc_frame_mm(xyzabc) -> np.ndarray:
    pose = np.asarray(xyzabc, dtype=float)
    if pose.shape != (6,):
        raise ValueError("Pose must contain six values: X, Y, Z, A, B, C.")
    frame = np.eye(4)
    frame[:3, :3] = abc_rotation_matrix(pose[3:])
    frame[:3, 3] = pose[:3]
    return frame


def abc_rotation_matrix(abc_deg) -> np.ndarray:
    a, b, c = np.radians(np.asarray(abc_deg, dtype=float))
    return rotation_z(a) @ rotation_y(b) @ rotation_x(c)


def outward_tcp_frame_mm(origin_mm, robot_origin_mm=ROBOT_BASE_ORIGIN_MM) -> np.ndarray:
    origin = np.asarray(origin_mm, dtype=float)
    robot_origin = np.asarray(robot_origin_mm, dtype=float)
    if origin.shape != (3,) or robot_origin.shape != (3,):
        raise ValueError("TCP and robot origins must each contain XYZ values.")
    x_axis = origin - robot_origin
    x_axis[2] = 0.0
    length = float(np.linalg.norm(x_axis))
    if length < 1e-12:
        x_axis = np.array([1.0, 0.0, 0.0], dtype=float)
    else:
        x_axis /= length
    z_axis = WORLD_UP_AXIS.copy()
    y_axis = np.cross(z_axis, x_axis)
    frame = np.eye(4)
    frame[:3, 0] = x_axis
    frame[:3, 1] = y_axis
    frame[:3, 2] = z_axis
    frame[:3, 3] = origin
    return frame


def rotation_x(angle: float) -> np.ndarray:
    cosine = float(np.cos(angle))
    sine = float(np.sin(angle))
    return np.array([[1.0, 0.0, 0.0], [0.0, cosine, -sine], [0.0, sine, cosine]], dtype=float)


def rotation_y(angle: float) -> np.ndarray:
    cosine = float(np.cos(angle))
    sine = float(np.sin(angle))
    return np.array([[cosine, 0.0, sine], [0.0, 1.0, 0.0], [-sine, 0.0, cosine]], dtype=float)


def rotation_z(angle: float) -> np.ndarray:
    cosine = float(np.cos(angle))
    sine = float(np.sin(angle))
    return np.array([[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]], dtype=float)


@dataclass
class SurfaceSelection:
    seed_face_index: int
    face_indices: np.ndarray


class RobotModel:
    def __init__(self, urdf_path: Path, home_q_deg, target_q_deg):
        self.urdf_path = urdf_path
        self.home_q_deg = tuple(home_q_deg)
        self.target_q_deg = tuple(target_q_deg)
        self.robot = self.load_robot()
        self.home_q = self.joint_values(self.home_q_deg)
        self.target_q = self.joint_values(self.target_q_deg)
        self.tcp_from_ik_end_mm = (
            np.linalg.inv(self.fk_mm(self.home_q, IK_END_LINK))
            @ self.tcp_frame_mm(self.home_q)
        )

    def load_robot(self):
        if not self.urdf_path.exists():
            raise FileNotFoundError(f"Robot URDF was not found: {self.urdf_path}")
        return rtb.ERobot.URDF(str(self.urdf_path))

    def joint_values(self, joint_deg) -> np.ndarray:
        if len(joint_deg) == self.robot.n:
            return np.radians(np.asarray(joint_deg, dtype=float))
        return np.zeros(self.robot.n)

    def set_home_joints_deg(self, joint_deg) -> None:
        values = np.asarray(joint_deg, dtype=float)
        if values.shape != (self.robot.n,) or not np.all(np.isfinite(values)):
            raise ValueError(f"Home position must contain {self.robot.n} finite joint values.")
        self.home_q_deg = tuple(float(value) for value in values)
        self.home_q = np.radians(values)

    def closest_equivalent_joints(
        self,
        q: np.ndarray,
        reference: np.ndarray,
    ) -> np.ndarray:
        """Choose legal revolutions closest to ``reference`` without wrapping axes.

        Wrist axes such as KUKA J6 can legally exceed 180 degrees.  Keeping the
        selected revolution here prevents an exact home value such as 240
        degrees from being silently converted to -120 degrees.
        """
        values = np.asarray(q, dtype=float).copy()
        reference_values = np.asarray(reference, dtype=float)
        limits = np.asarray(self.robot.qlim, dtype=float)
        if limits.shape != (2, self.robot.n):
            return values
        period = 2.0 * np.pi
        for index, value in enumerate(values):
            lower = float(limits[0, index])
            upper = float(limits[1, index])
            if not np.isfinite(lower) or not np.isfinite(upper):
                continue
            minimum_turn = int(np.ceil((lower - value) / period - 1e-12))
            maximum_turn = int(np.floor((upper - value) / period + 1e-12))
            if minimum_turn > maximum_turn:
                continue
            candidates = value + period * np.arange(minimum_turn, maximum_turn + 1)
            values[index] = candidates[
                int(np.argmin(np.abs(candidates - reference_values[index])))
            ]
        return values

    def wrapped_joints(self, q: np.ndarray) -> np.ndarray:
        return (np.asarray(q, dtype=float) + np.pi) % (2.0 * np.pi) - np.pi

    def fk(self, q: np.ndarray, link_name: str) -> np.ndarray:
        return self.robot.fkine(q, end=link_name).A

    def fk_mm(self, q: np.ndarray, link_name: str) -> np.ndarray:
        return self.frame_m_to_mm(self.fk(q, link_name))

    def urdf_flange_frame_mm(self, q: np.ndarray) -> np.ndarray:
        return self.fk_mm(q, FLANGE_LINK)

    def flange_frame_mm(self, q: np.ndarray) -> np.ndarray:
        return self.urdf_flange_frame_mm(q)

    def tcp_frame_mm(self, q: np.ndarray) -> np.ndarray:
        return self.fk_mm(q, END_EFFECTOR_LINK)

    def display_frame_mm(self, q: np.ndarray, link_name: str) -> np.ndarray:
        return self.fk_mm(q, link_name)

    def visual_frame_mm(self, q: np.ndarray, link_name: str) -> np.ndarray:
        return self.fk_mm(q, link_name)

    def generated_visual_meshes(self):
        return []

    def frame_m_to_mm(self, frame_m: np.ndarray) -> np.ndarray:
        frame_mm = np.asarray(frame_m, dtype=float).copy()
        frame_mm[:3, 3] *= MM_PER_METER
        return frame_mm

    def frame_mm_to_m(self, frame_mm: np.ndarray) -> np.ndarray:
        frame_m = np.asarray(frame_mm, dtype=float).copy()
        frame_m[:3, 3] *= METER_PER_MM
        return frame_m

    def abc_rotation_matrix(self, abc_deg) -> np.ndarray:
        return abc_rotation_matrix(abc_deg)

    def rotation_x(self, angle: float) -> np.ndarray:
        cosine = float(np.cos(angle))
        sine = float(np.sin(angle))
        return np.array([[1.0, 0.0, 0.0], [0.0, cosine, -sine], [0.0, sine, cosine]], dtype=float)

    def rotation_y(self, angle: float) -> np.ndarray:
        cosine = float(np.cos(angle))
        sine = float(np.sin(angle))
        return np.array([[cosine, 0.0, sine], [0.0, 1.0, 0.0], [-sine, 0.0, cosine]], dtype=float)

    def rotation_z(self, angle: float) -> np.ndarray:
        cosine = float(np.cos(angle))
        sine = float(np.sin(angle))
        return np.array([[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]], dtype=float)

    def visual_links(self):
        root = ET.parse(self.urdf_path).getroot()
        for link in root.findall("link"):
            link_name = link.attrib.get("name", "")
            visual = link.find("visual")
            if visual is None:
                continue

            mesh_element = visual.find("geometry/mesh")
            if mesh_element is None:
                continue

            color = self.visual_color(visual)
            mesh_path = self.urdf_path.parent / mesh_element.attrib["filename"]
            yield link_name, mesh_path.resolve(), color

    def visual_color(self, visual) -> list[float]:
        material_color = visual.find("material/color")
        if material_color is None:
            return [1.0, 0.48, 0.0, 1.0]
        rgba = material_color.attrib.get("rgba")
        if not rgba:
            return [1.0, 0.48, 0.0, 1.0]
        return [float(value) for value in rgba.split()]

    def frame_links(self) -> list[tuple[str, float]]:
        links = []
        for link in self.robot.links:
            if link.name.lower() in {TOOL_MOUNT_LINK.lower(), TOOL_LINK.lower()}:
                continue
            try:
                self.fk(self.home_q, link.name)
            except (ValueError, TypeError):
                continue
            if link.name.lower() == END_EFFECTOR_LINK.lower():
                length = TCP_FRAME_LENGTH_MM
            elif link.name.lower() == FLANGE_LINK.lower():
                length = FLANGE_FRAME_LENGTH_MM
            else:
                length = ROBOT_FRAME_LENGTH_MM
            links.append((link.name, length))
        return links

    def trajectory(self, steps: int) -> list[np.ndarray]:
        blend = np.linspace(0.0, 1.0, steps)
        blend = blend * blend * (3.0 - 2.0 * blend)
        return [self.home_q * (1.0 - value) + self.target_q * value for value in blend]

    def solve_ik_path(
        self,
        target_frames_mm: list[np.ndarray],
        cancel_check=None,
    ) -> list[np.ndarray]:
        q_values = []
        seed = self.home_q.copy()
        for index, tcp_target_frame_mm in enumerate(target_frames_mm):
            if cancel_check is not None:
                cancel_check()
            ik_target_frame_mm = tcp_target_frame_mm @ np.linalg.inv(self.tcp_from_ik_end_mm)
            ik_target_frame_m = self.frame_mm_to_m(ik_target_frame_mm)
            q, _, _ = self.solve_ik(ik_target_frame_m, seed, cancel_check)
            q = self.closest_equivalent_joints(q, seed)
            if cancel_check is not None:
                cancel_check()
            actual_tcp_frame_mm = self.tcp_frame_mm(q)
            position_error_mm = float(
                np.linalg.norm(actual_tcp_frame_mm[:3, 3] - tcp_target_frame_mm[:3, 3])
            )
            rotation_error = self.rotation_error_deg(
                actual_tcp_frame_mm[:3, :3],
                tcp_target_frame_mm[:3, :3],
            )
            if position_error_mm > 50.0:
                print(
                    f"Warning: IK frame {index} position error is {position_error_mm:.1f} mm; "
                    f"rotation error {rotation_error:.2f} deg."
                )
            q_values.append(q)
            seed = q
        return q_values

    def solve_ik(
        self,
        target_frame: np.ndarray,
        seed: np.ndarray,
        cancel_check=None,
    ) -> tuple[np.ndarray, float, float]:
        best_q = seed.copy()
        best_position_error = float("inf")
        best_rotation_error = float("inf")
        front_seed = np.asarray(seed, dtype=float).copy()
        front_seed[0] = 0.0
        seed_candidates = [seed, front_seed, self.home_q, np.zeros(self.robot.n)]
        for candidate in seed_candidates:
            if cancel_check is not None:
                cancel_check()
            q, position_error, rotation_error, score = self.solve_ik_candidate(
                target_frame,
                seed,
                candidate,
                cancel_check,
            )
            if score < self.ik_score(best_q, seed, best_position_error, best_rotation_error):
                best_q = q
                best_position_error = position_error
                best_rotation_error = rotation_error
            if position_error < 1e-4 and rotation_error < 0.05:
                return q, position_error, rotation_error

        if best_position_error * MM_PER_METER > IK_RECOVERY_ERROR_MM:
            for candidate_deg in IK_RECOVERY_SEEDS_DEG:
                if cancel_check is not None:
                    cancel_check()
                candidate = self.joint_values(candidate_deg)
                q, position_error, rotation_error, score = self.solve_ik_candidate(
                    target_frame,
                    seed,
                    candidate,
                    cancel_check,
                )
                if score < self.ik_score(best_q, seed, best_position_error, best_rotation_error):
                    best_q = q
                    best_position_error = position_error
                    best_rotation_error = rotation_error
        return best_q, best_position_error, best_rotation_error

    def solve_ik_candidate(
        self,
        target_frame: np.ndarray,
        seed: np.ndarray,
        candidate: np.ndarray,
        cancel_check=None,
    ) -> tuple[np.ndarray, float, float, float]:
        if cancel_check is not None:
            cancel_check()
        solution = self.robot.ikine_LM(
            SE3(target_frame),
            end=IK_END_LINK,
            q0=candidate,
            ilimit=IK_CANDIDATE_ITERATION_LIMIT,
            slimit=IK_CANDIDATE_SEARCH_LIMIT,
            tol=IK_CANDIDATE_TOLERANCE,
            joint_limits=True,
            method="chan",
        )
        if cancel_check is not None:
            cancel_check()
        q = np.asarray(solution.q, dtype=float)
        actual = self.robot.fkine(q, end=IK_END_LINK).A
        position_error = float(np.linalg.norm(actual[:3, 3] - target_frame[:3, 3]))
        rotation_error = self.rotation_error_deg(actual[:3, :3], target_frame[:3, :3])
        score = self.ik_score(q, seed, position_error, rotation_error)
        return q, position_error, rotation_error, score

    def ik_score(self, q: np.ndarray, seed: np.ndarray, position_error_m: float, rotation_error_deg: float) -> float:
        if not np.isfinite(position_error_m) or not np.isfinite(rotation_error_deg):
            return float("inf")
        q_deg = np.degrees(self.wrapped_joints(q))
        seed_delta_deg = np.degrees(self.wrapped_joints(q - seed))
        home_delta_deg = np.degrees(self.wrapped_joints(q - self.home_q))
        base_overtravel = max(0.0, abs(float(q_deg[0])) - IK_FRONT_J1_LIMIT_DEG)
        return (
            position_error_m * MM_PER_METER
            + rotation_error_deg
            + base_overtravel * IK_BASE_SIDE_PENALTY
            + float(np.linalg.norm(seed_delta_deg)) * IK_CONTINUITY_PENALTY
            + float(np.linalg.norm(home_delta_deg)) * IK_HOME_POSTURE_PENALTY
        )

    def rotation_error_deg(self, actual: np.ndarray, target: np.ndarray) -> float:
        delta = actual.T @ target
        value = (np.trace(delta) - 1.0) * 0.5
        return float(np.degrees(np.arccos(np.clip(value, -1.0, 1.0))))


class WorkObjectModel:
    def __init__(
        self,
        stl_path: Path,
        scale: float = STL_UNITS_TO_MM,
        xyzabc: np.ndarray = WORKOBJECT_XYZABC,
        wcs_xyzabc: np.ndarray = WCS_XYZABC,
    ):
        self.stl_path = stl_path
        self.scale = float(scale)
        self.xyzabc = np.asarray(xyzabc, dtype=float)
        if self.xyzabc.shape != (6,):
            raise ValueError("Workobject pose must contain six values: X, Y, Z, A, B, C.")
        self.wcs_xyzabc = np.asarray(wcs_xyzabc, dtype=float)
        self.local_frame_mm = xyzabc_frame_mm(self.xyzabc)
        self.wcs_frame_mm = xyzabc_frame_mm(self.wcs_xyzabc)
        self.frame_mm = self.wcs_frame_mm @ self.local_frame_mm
        self.position = self.frame_mm[:3, 3]
        self.abc_deg = self.xyzabc[3:]
        self.mesh = self.load_mesh()

    def load_mesh(self) -> trimesh.Trimesh:
        if not self.stl_path.exists():
            raise FileNotFoundError(f"Workobject STL was not found: {self.stl_path}")
        mesh = trimesh.load(self.stl_path, force="mesh")
        if mesh.is_empty:
            file_size = self.stl_path.stat().st_size
            if self.stl_path.suffix.lower() == ".stl" and file_size <= 84:
                raise ValueError(
                    f"Workobject STL has no triangles: {self.stl_path}. "
                    "Choose/export an STL that contains surface geometry."
                )
            raise ValueError(f"Workobject mesh loaded with no geometry: {self.stl_path}")
        mesh.apply_translation(-mesh.centroid)
        mesh.apply_scale(self.scale)
        mesh.apply_transform(self.pose_frame_mm())
        return mesh

    def pose_frame_mm(self, include_position: bool = True) -> np.ndarray:
        frame = self.frame_mm.copy()
        if not include_position:
            frame[:3, 3] = 0.0
        return frame

    def pyvista_mesh(self, face_indices: np.ndarray | None = None) -> pv.PolyData:
        faces = self.mesh.faces if face_indices is None else self.mesh.faces[np.asarray(face_indices, dtype=int)]
        pyvista_faces = np.hstack((np.full((len(faces), 1), 3), faces))
        return pv.PolyData(self.mesh.vertices, pyvista_faces)

    def abc_rotation_matrix(self, abc_deg) -> np.ndarray:
        return abc_rotation_matrix(abc_deg)

    def rotation_x(self, angle: float) -> np.ndarray:
        cosine = float(np.cos(angle))
        sine = float(np.sin(angle))
        return np.array([[1.0, 0.0, 0.0], [0.0, cosine, -sine], [0.0, sine, cosine]], dtype=float)

    def rotation_y(self, angle: float) -> np.ndarray:
        cosine = float(np.cos(angle))
        sine = float(np.sin(angle))
        return np.array([[cosine, 0.0, sine], [0.0, 1.0, 0.0], [-sine, 0.0, cosine]], dtype=float)

    def rotation_z(self, angle: float) -> np.ndarray:
        cosine = float(np.cos(angle))
        sine = float(np.sin(angle))
        return np.array([[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]], dtype=float)


class SurfaceSelector:
    def __init__(self, workobject: WorkObjectModel, normal_angle_deg: float = SURFACE_NORMAL_ANGLE_DEG):
        self.workobject = workobject
        self.normal_angle_deg = float(normal_angle_deg)
        self.selection: SurfaceSelection | None = None
        self.plotter: pv.Plotter | None = None

    def select(self) -> SurfaceSelection:
        self.plotter = pv.Plotter(title="Select STL Surface")
        self.add_base_mesh()
        self.add_help_text()
        self.add_done_button()
        self.plotter.enable_surface_point_picking(
            callback=self.on_pick,
            picker="cell",
            use_picker=True,
            left_clicking=True,
            show_point=True,
            point_size=14,
            color="red",
            show_message=False,
        )
        self.plotter.add_key_event("d", self.finish)
        self.plotter.add_key_event("Return", self.finish)
        self.plotter.show(auto_close=False)
        self.plotter.close()
        if self.selection is None:
            raise RuntimeError("No STL surface was selected.")
        return self.selection

    def add_base_mesh(self) -> None:
        self.plotter.add_mesh(
            self.workobject.pyvista_mesh(),
            color="lightgray",
            show_edges=True,
            edge_color="gray",
            opacity=0.86,
            name="workobject",
        )

    def add_help_text(self) -> None:
        self.plotter.add_text(
            "Click one face on the STL surface.\n"
            "Connected faces with similar normals are highlighted.\n"
            "Press d / Enter or click Done when correct.",
            position="upper_left",
            font_size=10,
            color="black",
            name="help",
        )

    def add_done_button(self) -> None:
        self.plotter.add_checkbox_button_widget(
            self.finish_from_button,
            value=False,
            position=(10, 10),
            size=24,
            color_on="lime",
            color_off="gray",
            background_color="black",
        )
        self.plotter.add_text("Done", position=(42, 12), font_size=9, color="black", name="done_label")

    def finish_from_button(self, _state: bool = False) -> None:
        self.finish()

    def finish(self) -> None:
        if self.selection is None:
            self.plotter.add_text(
                "Select a surface first.",
                position="lower_left",
                font_size=10,
                color="black",
                name="result",
            )
            self.plotter.render()
            return
        self.plotter.close()

    def on_pick(self, _point, picker) -> None:
        face_index = int(picker.GetCellId())
        if face_index < 0:
            return
        face_indices = self.connected_surface_faces(face_index)
        self.selection = SurfaceSelection(face_index, face_indices)
        self.show_selected_surface()

    def show_selected_surface(self) -> None:
        self.plotter.add_mesh(
            self.workobject.pyvista_mesh(self.selection.face_indices),
            color="orange",
            show_edges=True,
            edge_color="black",
            opacity=0.72,
            name="selected_surface",
            pickable=False,
        )
        self.plotter.add_text(
            f"Selected face {self.selection.seed_face_index}; patch faces: {len(self.selection.face_indices)}.",
            position="lower_left",
            font_size=10,
            color="black",
            name="result",
        )
        self.plotter.render()

    def connected_surface_faces(self, seed_face_index: int) -> np.ndarray:
        mesh = self.workobject.mesh
        face_normals = np.asarray(mesh.face_normals, dtype=float)
        seed_normal = self.normalize(face_normals[seed_face_index])
        min_dot = np.cos(np.radians(self.normal_angle_deg))
        adjacency = {index: [] for index in range(len(mesh.faces))}
        for face_a, face_b in mesh.face_adjacency:
            adjacency[int(face_a)].append(int(face_b))
            adjacency[int(face_b)].append(int(face_a))

        selected = set()
        queue = [int(seed_face_index)]
        while queue:
            face_index = queue.pop()
            if face_index in selected:
                continue
            normal = self.normalize(face_normals[face_index])
            if float(np.dot(normal, seed_normal)) < min_dot:
                continue
            selected.add(face_index)
            queue.extend(adjacency[face_index])
        return np.array(sorted(selected), dtype=int)

    def normalize(self, vector: np.ndarray) -> np.ndarray:
        length = float(np.linalg.norm(vector))
        if length < 1e-12:
            return np.array([0.0, 0.0, 1.0], dtype=float)
        return np.asarray(vector, dtype=float) / length


class SurfacePath:
    def __init__(
        self,
        workobject: WorkObjectModel,
        selection: SurfaceSelection,
        line_spacing: float = SURFACE_LINE_SPACING_MM,
        point_spacing: float = SURFACE_POINT_SPACING_MM,
        manual_points: np.ndarray | None = None,
    ):
        self.workobject = workobject
        self.selection = selection
        self.line_spacing = float(line_spacing)
        self.point_spacing = float(point_spacing)
        self.manual_points = None if manual_points is None else np.asarray(manual_points, dtype=float)
        self.points: np.ndarray = np.empty((0, 3), dtype=float)
        self.frames: list[np.ndarray] = []
        self.normal = np.array([0.0, 0.0, 1.0], dtype=float)
        if self.manual_points is None:
            self.generate()
        else:
            self.generate_manual()

    def generate(self) -> None:
        mesh = self.workobject.mesh
        face_indices = np.asarray(self.selection.face_indices, dtype=int)
        triangles = np.asarray(mesh.triangles[face_indices], dtype=float)
        face_normals = np.asarray(mesh.face_normals[face_indices], dtype=float)
        face_areas = np.asarray(mesh.area_faces[face_indices], dtype=float)
        self.normal = self.selected_surface_normal(face_normals, face_areas)

        origin = np.mean(triangles.reshape(-1, 3), axis=0)
        u_axis = self.fallback_tangent(self.normal)
        v_axis = self.normalize(np.cross(self.normal, u_axis))
        uv_points = self.project_points(triangles.reshape(-1, 3), origin, u_axis, v_axis)
        uv_min = uv_points.min(axis=0)
        uv_max = uv_points.max(axis=0)
        path_points = self.scanline_points(triangles, origin, u_axis, v_axis, uv_min, uv_max)
        self.points = np.asarray(path_points, dtype=float)
        self.frames = self.make_frames()

    def generate_manual(self) -> None:
        if self.manual_points.ndim != 2 or self.manual_points.shape[1] != 3 or len(self.manual_points) < 2:
            raise ValueError("Drawn robot path must contain at least two XYZ points.")
        mesh = self.workobject.mesh
        face_indices = np.asarray(self.selection.face_indices, dtype=int)
        face_normals = np.asarray(mesh.face_normals[face_indices], dtype=float)
        face_areas = np.asarray(mesh.area_faces[face_indices], dtype=float)
        self.normal = self.selected_surface_normal(face_normals, face_areas)
        self.points = self.sample_polyline(self.manual_points)
        self.frames = self.make_frames()

    def selected_surface_normal(self, face_normals: np.ndarray, face_areas: np.ndarray) -> np.ndarray:
        normal = self.normalize(np.sum(face_normals * face_areas[:, None], axis=0))
        return -normal if float(np.dot(normal, WORLD_UP_AXIS)) < 0.0 else normal

    def sampled_frames(self, max_count: int) -> list[np.ndarray]:
        if len(self.frames) <= max_count:
            return self.frames
        indices = np.linspace(0, len(self.frames) - 1, max_count).astype(int)
        return [self.frames[int(index)] for index in indices]

    def target_frames(self, max_count: int = MAX_IK_FRAMES, standoff: float = TOOL_STANDOFF_MM) -> list[np.ndarray]:
        frames = []
        tcp_from_path = xyzabc_frame_mm(TCP_XYZABC_FROM_PATH)
        for frame in self.sampled_frames(max_count):
            target = frame.copy()
            target[:3, 3] = target[:3, 3] + self.normal * standoff
            target = target @ tcp_from_path
            frames.append(target)
        return frames

    def scanline_points(self, triangles, origin, u_axis, v_axis, uv_min, uv_max) -> list[np.ndarray]:
        path_points = []
        v_values = np.arange(uv_min[1], uv_max[1] + self.line_spacing * 0.5, self.line_spacing)
        for line_index, v_value in enumerate(v_values):
            segments = self.scanline_segments(triangles, origin, u_axis, v_axis, v_value)
            if line_index % 2:
                segments = list(reversed(segments))
            for segment in segments:
                path_points.extend(self.sample_segment(segment, reverse=bool(line_index % 2)))
        return path_points

    def scanline_segments(self, triangles, origin, u_axis, v_axis, v_value) -> list[tuple[np.ndarray, np.ndarray]]:
        segments = []
        for triangle in triangles:
            tri_uv = self.project_points(triangle, origin, u_axis, v_axis)
            intersections = []
            for edge_index in range(3):
                next_index = (edge_index + 1) % 3
                uv_a = tri_uv[edge_index]
                uv_b = tri_uv[next_index]
                d_a = uv_a[1] - v_value
                d_b = uv_b[1] - v_value
                if abs(d_a) < 1e-9 and abs(d_b) < 1e-9:
                    continue
                if d_a * d_b > 0.0:
                    continue
                denominator = d_a - d_b
                if abs(denominator) < 1e-12:
                    continue
                amount = d_a / denominator
                if -1e-9 <= amount <= 1.0 + 1e-9:
                    point = triangle[edge_index] + (triangle[next_index] - triangle[edge_index]) * amount
                    intersections.append(point)
            if len(intersections) >= 2:
                points = sorted(intersections[:2], key=lambda point: float((point - origin) @ u_axis))
                segments.append((points[0], points[1]))
        segments.sort(key=lambda segment: float(((segment[0] + segment[1]) * 0.5 - origin) @ u_axis))
        return segments

    def sample_segment(self, segment: tuple[np.ndarray, np.ndarray], reverse: bool) -> list[np.ndarray]:
        start, end = segment
        length = float(np.linalg.norm(end - start))
        sample_count = max(2, int(np.ceil(length / max(self.point_spacing, 1e-9))) + 1)
        values = np.linspace(0.0, 1.0, sample_count)
        if reverse:
            values = values[::-1]
        return [start * (1.0 - value) + end * value for value in values]

    def sample_polyline(self, points: np.ndarray) -> np.ndarray:
        sampled: list[np.ndarray] = []
        for start, end in zip(points[:-1], points[1:]):
            segment_points = self.sample_segment((start, end), reverse=False)
            if sampled:
                segment_points = segment_points[1:]
            sampled.extend(segment_points)
        return np.asarray(sampled, dtype=float)

    def make_frames(self) -> list[np.ndarray]:
        frames = []
        if len(self.points) == 0:
            return frames
        for point in self.points:
            frames.append(outward_tcp_frame_mm(point))
        return frames

    def point_tangent(self, index: int) -> np.ndarray:
        if len(self.points) == 1:
            return self.fallback_tangent(self.normal)
        if index == 0:
            tangent = self.points[1] - self.points[0]
        elif index == len(self.points) - 1:
            tangent = self.points[-1] - self.points[-2]
        else:
            tangent = self.points[index + 1] - self.points[index - 1]
        return self.normalize(tangent)

    def frame_from_axes(self, origin: np.ndarray, x_axis: np.ndarray, z_axis: np.ndarray) -> np.ndarray:
        x_axis = self.normalize(x_axis - z_axis * float(np.dot(x_axis, z_axis)))
        y_axis = self.normalize(np.cross(z_axis, x_axis))
        x_axis = self.normalize(np.cross(y_axis, z_axis))
        frame = np.eye(4)
        frame[:3, 0] = x_axis
        frame[:3, 1] = y_axis
        frame[:3, 2] = z_axis
        frame[:3, 3] = origin
        return frame

    def project_points(self, points: np.ndarray, origin: np.ndarray, u_axis: np.ndarray, v_axis: np.ndarray) -> np.ndarray:
        relative = points - origin
        return np.column_stack((relative @ u_axis, relative @ v_axis))

    def fallback_tangent(self, normal: np.ndarray) -> np.ndarray:
        reference = np.array([1.0, 0.0, 0.0], dtype=float)
        if abs(float(np.dot(reference, normal))) > 0.9:
            reference = np.array([0.0, 1.0, 0.0], dtype=float)
        return self.normalize(reference - normal * float(np.dot(reference, normal)))

    def normalize(self, vector: np.ndarray) -> np.ndarray:
        length = float(np.linalg.norm(vector))
        if length < 1e-12:
            return np.array([1.0, 0.0, 0.0], dtype=float)
        return np.asarray(vector, dtype=float) / length

    def abc_rotation_matrix(self, abc_deg) -> np.ndarray:
        return abc_rotation_matrix(abc_deg)

    def rotation_x(self, angle: float) -> np.ndarray:
        cosine = float(np.cos(angle))
        sine = float(np.sin(angle))
        return np.array([[1.0, 0.0, 0.0], [0.0, cosine, -sine], [0.0, sine, cosine]], dtype=float)

    def rotation_y(self, angle: float) -> np.ndarray:
        cosine = float(np.cos(angle))
        sine = float(np.sin(angle))
        return np.array([[cosine, 0.0, sine], [0.0, 1.0, 0.0], [-sine, 0.0, cosine]], dtype=float)

    def rotation_z(self, angle: float) -> np.ndarray:
        cosine = float(np.cos(angle))
        sine = float(np.sin(angle))
        return np.array([[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]], dtype=float)


class RobotHtmlSimulator:
    def __init__(
        self,
        robot_model: RobotModel,
        output_path: Path,
        workobject: WorkObjectModel | None = None,
        surface_path: SurfacePath | None = None,
        mesh_reduction: float = MESH_REDUCTION,
        animation_frames: int = ANIMATION_FRAMES,
        animation_frame_ms: int = ANIMATION_FRAME_MS,
        home_transition_frames: int = HOME_TRANSITION_FRAMES,
        cancel_check=None,
    ):
        self.robot_model = robot_model
        self.output_path = output_path
        self.workobject = workobject
        self.surface_path = surface_path
        self.mesh_reduction = mesh_reduction
        self.animation_frame_ms = animation_frame_ms
        self.cancel_check = cancel_check
        self.check_cancelled()
        self.target_frames = self.surface_path.target_frames() if self.surface_path is not None else []
        self.meshes: list[tuple[str, pv.PolyData]] = []
        self.frame_links = self.robot_model.frame_links()
        self.animated_trace_indices: list[int] = []
        self.path_trace_indices: list[int] = []
        self.robot_motion_q = (
            self.robot_model.solve_ik_path(self.target_frames, self.cancel_check)
            if self.target_frames
            else []
        )
        self.check_cancelled()
        self.process_animation_frames = self.path_frame_count(animation_frames)
        process_q = self.interpolate_joint_path(
            self.robot_motion_q,
            self.process_animation_frames,
        )
        process_targets = self.interpolate_target_frames(
            self.target_frames,
            self.process_animation_frames,
        )
        process_source_indices = self.interpolate_source_indices(
            len(self.robot_motion_q),
            self.process_animation_frames,
        )
        (
            self.playback_q,
            self.playback_target_frames,
            self.playback_phases,
            self.playback_process_indices,
        ) = self.with_home_transitions(
            process_q,
            process_targets,
            process_source_indices,
            home_transition_frames,
        )
        self.animation_frames = (
            len(self.playback_q) if self.playback_q else self.process_animation_frames
        )

    def check_cancelled(self) -> None:
        if self.cancel_check is not None:
            self.cancel_check()

    def path_frame_count(self, fallback_count: int) -> int:
        if self.surface_path is None:
            return fallback_count
        return max(fallback_count, len(self.target_frames), 1)

    def interpolate_joint_path(self, q_values: list[np.ndarray], frame_count: int) -> list[np.ndarray]:
        if not q_values:
            return []
        if frame_count <= 1:
            return [q_values[0].copy()]
        if len(q_values) == 1:
            return [q_values[0].copy() for _index in range(frame_count)]

        source_positions = np.linspace(0.0, 1.0, len(q_values))
        playback_positions = np.linspace(0.0, 1.0, frame_count)
        q_array = np.asarray(q_values, dtype=float)
        interpolated = []
        for position in playback_positions:
            self.check_cancelled()
            upper = int(np.searchsorted(source_positions, position, side="right"))
            upper = min(max(upper, 1), len(source_positions) - 1)
            lower = upper - 1
            span = source_positions[upper] - source_positions[lower]
            blend = 0.0 if span <= 1e-12 else (position - source_positions[lower]) / span
            delta = q_array[upper] - q_array[lower]
            interpolated.append(q_array[lower] + delta * blend)
        return interpolated

    def interpolate_source_indices(self, source_count: int, frame_count: int) -> list[int]:
        if source_count <= 0 or frame_count <= 0:
            return []
        if source_count == 1:
            return [0] * frame_count
        return [
            int(np.clip(np.rint(value), 0, source_count - 1))
            for value in np.linspace(0.0, source_count - 1, frame_count)
        ]

    def with_home_transitions(
        self,
        process_q: list[np.ndarray],
        process_targets: list[np.ndarray],
        process_source_indices: list[int],
        transition_frames: int,
    ) -> tuple[list[np.ndarray], list[np.ndarray], list[str], list[int | None]]:
        if not process_q:
            return [], [], [], []
        transition_count = max(1, int(transition_frames))
        home_q = np.asarray(self.robot_model.home_q, dtype=float).copy()
        approach_q = [
            home_q * (1.0 - blend) + process_q[0] * blend
            for blend in np.linspace(0.0, 1.0, transition_count + 1)[:-1]
        ]
        return_q = [
            process_q[-1] * (1.0 - blend) + home_q * blend
            for blend in np.linspace(0.0, 1.0, transition_count + 1)[1:]
        ]
        approach_targets = [self.robot_model.tcp_frame_mm(q) for q in approach_q]
        return_targets = [self.robot_model.tcp_frame_mm(q) for q in return_q]
        phases = (
            ["home_start"]
            + ["approach"] * (transition_count - 1)
            + ["process"] * len(process_q)
            + ["return"] * (transition_count - 1)
            + ["home_end"]
        )
        process_indices: list[int | None] = (
            [None] * transition_count
            + list(process_source_indices)
            + [None] * transition_count
        )
        playback_q = approach_q + list(process_q) + return_q
        playback_targets = approach_targets + list(process_targets) + return_targets
        if not (
            len(playback_q)
            == len(playback_targets)
            == len(phases)
            == len(process_indices)
        ):
            raise RuntimeError("Robot playback phases are not aligned.")
        return playback_q, playback_targets, phases, process_indices

    def interpolate_target_frames(self, frames: list[np.ndarray], frame_count: int) -> list[np.ndarray]:
        if not frames:
            return []
        if frame_count <= 1:
            return [frames[0].copy()]
        if len(frames) == 1:
            return [frames[0].copy() for _index in range(frame_count)]

        source_positions = np.linspace(0.0, 1.0, len(frames))
        playback_positions = np.linspace(0.0, 1.0, frame_count)
        interpolated = []
        for position in playback_positions:
            self.check_cancelled()
            upper = int(np.searchsorted(source_positions, position, side="right"))
            upper = min(max(upper, 1), len(source_positions) - 1)
            lower = upper - 1
            span = source_positions[upper] - source_positions[lower]
            blend = 0.0 if span <= 1e-12 else (position - source_positions[lower]) / span
            frame = frames[lower].copy()
            frame[:3, 3] = frames[lower][:3, 3] * (1.0 - blend) + frames[upper][:3, 3] * blend
            interpolated.append(frame)
        return interpolated

    def figure(self) -> go.Figure:
        self.check_cancelled()
        figure = go.Figure(data=self.initial_traces(), frames=self.animation_data())
        self.check_cancelled()
        figure.update_layout(
            title="KR10 Robot HTML Simulation",
            scene=dict(
                xaxis_title="X (mm)",
                yaxis_title="Y (mm)",
                zaxis_title="Z (mm)",
                aspectmode="data",
                camera=dict(eye=dict(x=1.7, y=-1.5, z=1.0)),
            ),
            updatemenus=[self.playback_buttons()],
            sliders=[self.frame_slider()],
            margin=dict(l=0, r=0, t=42, b=0),
            showlegend=False,
        )
        return figure

    def write(self) -> Path:
        figure = self.figure()
        self.output_path.parent.mkdir(parents=True, exist_ok=True)
        pio.write_html(
            figure,
            file=self.output_path,
            include_plotlyjs=True,
            auto_open=False,
            config=dict(scrollZoom=True, responsive=True, displaylogo=False),
            post_script=self.click_readout_script(),
        )
        return self.output_path

    def open(self) -> None:
        try:
            os.startfile(self.output_path.resolve())
        except OSError as exc:
            print(f"Could not open HTML viewer automatically: {exc}")
            print(f"Open this file manually: {self.output_path.resolve()}")

    def initial_traces(self) -> list[go.BaseTraceType]:
        self.check_cancelled()
        traces: list[go.BaseTraceType] = [self.floor_trace()]
        traces.extend(self.axis_traces(xyzabc_frame_mm(WCS_XYZABC), WCS_FRAME_LENGTH_MM, "WCS"))
        self.add_workobject_traces(traces)
        self.add_robot_mesh_traces(traces)
        self.add_robot_frame_traces(traces)
        self.add_path_traces(traces)
        return traces

    def initial_robot_q(self) -> np.ndarray:
        if self.playback_q:
            return self.playback_q[0]
        return self.robot_model.home_q

    def add_robot_mesh_traces(self, traces: list[go.BaseTraceType]) -> None:
        for link_name, mesh_path, color in self.robot_model.visual_links():
            self.check_cancelled()
            mesh = self.load_mesh(mesh_path)
            transform = self.robot_model.visual_frame_mm(self.initial_robot_q(), link_name)
            self.meshes.append((link_name, mesh))
            traces.append(self.mesh_trace(mesh, transform, color, link_name))
            self.animated_trace_indices.append(len(traces) - 1)
        for link_name, mesh, color in self.robot_model.generated_visual_meshes():
            self.check_cancelled()
            transform = self.robot_model.visual_frame_mm(self.initial_robot_q(), link_name)
            self.meshes.append((link_name, mesh))
            traces.append(self.mesh_trace(mesh, transform, color, link_name))
            self.animated_trace_indices.append(len(traces) - 1)

    def add_robot_frame_traces(self, traces: list[go.BaseTraceType]) -> None:
        for link_name, length in self.frame_links:
            self.check_cancelled()
            transform = self.robot_model.display_frame_mm(self.initial_robot_q(), link_name)
            traces.extend(self.axis_traces(transform, length, link_name))
            self.animated_trace_indices.extend([len(traces) - 3, len(traces) - 2, len(traces) - 1])

    def add_workobject_traces(self, traces: list[go.BaseTraceType]) -> None:
        if self.workobject is None:
            return
        traces.append(self.trimesh_trace(self.workobject.mesh, [0.72, 0.72, 0.72, 0.28], "Workobject"))
        traces.extend(self.axis_traces(self.workobject.pose_frame_mm(), WORKOBJECT_FRAME_LENGTH_MM, "Workobject"))
        if self.surface_path is not None:
            faces = self.surface_path.selection.face_indices
            selected_mesh = self.workobject.mesh.submesh([faces], append=True, repair=False)
            traces.append(self.trimesh_trace(selected_mesh, [1.0, 0.55, 0.0, 0.82], "Selected surface"))

    def add_path_traces(self, traces: list[go.BaseTraceType]) -> None:
        if self.surface_path is None or len(self.surface_path.points) == 0:
            return
        points = self.surface_path.points
        traces.append(
            go.Scatter3d(
                x=points[:, 0],
                y=points[:, 1],
                z=points[:, 2],
                mode="lines+markers",
                line=dict(color="cyan", width=5),
                marker=dict(size=5, color="cyan"),
                name="Surface path",
                customdata=self.path_point_customdata(points),
                hovertemplate=self.pose_hover_template("Path point"),
            )
        )
        self.add_static_path_frame_traces(traces)
        target_frame = (
            self.playback_target_frames[0]
            if self.playback_target_frames
            else self.surface_path.frames[0]
        )
        tcp_frame = self.robot_model.tcp_frame_mm(self.initial_robot_q()) if self.robot_motion_q else target_frame
        traces.append(self.path_marker_trace(target_frame))
        traces.extend(self.axis_traces(tcp_frame, TCP_FRAME_LENGTH_MM, "TCP"))
        self.path_trace_indices.extend([len(traces) - 4, len(traces) - 3, len(traces) - 2, len(traces) - 1])
        self.animated_trace_indices.extend(self.path_trace_indices)

    def add_static_path_frame_traces(self, traces: list[go.BaseTraceType]) -> None:
        for index, frame in enumerate(self.surface_path.frames):
            self.check_cancelled()
            if index % max(1, PATH_FRAME_DISPLAY_STEP):
                continue
            traces.extend(self.axis_traces(frame, PATH_FRAME_LENGTH_MM, f"Path frame {index}"))

    def animation_data(self) -> list[go.Frame]:
        frames = []
        for index in range(self.animation_frames):
            self.check_cancelled()
            frames.append(
                go.Frame(
                    name=str(index),
                    data=self.animation_frame_traces(index),
                    traces=self.animated_trace_indices,
                )
            )
        return frames

    def animation_frame_traces(self, index: int) -> list[go.BaseTraceType]:
        if self.surface_path is not None:
            return self.path_frame_traces(index)
        q = self.robot_model.trajectory(self.animation_frames)[index]
        return self.robot_frame_traces(q)

    def robot_frame_traces(self, q: np.ndarray) -> list[go.BaseTraceType]:
        traces: list[go.BaseTraceType] = []
        for link_name, mesh in self.meshes:
            self.check_cancelled()
            transform = self.robot_model.visual_frame_mm(q, link_name)
            traces.append(self.mesh_frame_trace(mesh, transform))
        for link_name, length in self.frame_links:
            self.check_cancelled()
            transform = self.robot_model.display_frame_mm(q, link_name)
            traces.extend(self.axis_frame_traces(transform, length))
        return traces

    def path_frame_traces(self, index: int) -> list[go.BaseTraceType]:
        frame_index = min(index, len(self.playback_q) - 1)
        q = self.playback_q[frame_index]
        target_frame = self.playback_target_frames[frame_index]
        tcp_frame = self.robot_model.tcp_frame_mm(q)
        traces = self.robot_frame_traces(q)
        traces.append(self.path_marker_trace(target_frame))
        traces.extend(self.axis_frame_traces(tcp_frame, TCP_FRAME_LENGTH_MM))
        return traces

    def load_mesh(self, mesh_path: Path) -> pv.PolyData:
        mesh = pv.read(mesh_path).extract_surface(algorithm="dataset_surface").triangulate().clean()
        if mesh.n_cells > 2500:
            mesh = mesh.decimate(self.mesh_reduction).clean()
        mesh.points *= MM_PER_METER
        return mesh

    def mesh_trace(self, mesh: pv.PolyData, transform: np.ndarray, color: list[float], name: str) -> go.Mesh3d:
        faces = mesh.faces.reshape((-1, 4))[:, 1:]
        vertices = self.transform_points(np.asarray(mesh.points, dtype=float), transform)
        rgb = [int(np.clip(channel, 0.0, 1.0) * 255) for channel in color[:3]]
        opacity = float(color[3]) if len(color) > 3 else 1.0
        return go.Mesh3d(
            x=vertices[:, 0],
            y=vertices[:, 1],
            z=vertices[:, 2],
            i=faces[:, 0],
            j=faces[:, 1],
            k=faces[:, 2],
            color=f"rgb({rgb[0]},{rgb[1]},{rgb[2]})",
            opacity=opacity,
            name=name,
            hoverinfo="name",
            flatshading=False,
            lighting=dict(ambient=0.45, diffuse=0.75, specular=0.25, roughness=0.7),
        )

    def trimesh_trace(self, mesh: trimesh.Trimesh, color: list[float], name: str) -> go.Mesh3d:
        rgb = [int(np.clip(channel, 0.0, 1.0) * 255) for channel in color[:3]]
        opacity = float(color[3]) if len(color) > 3 else 1.0
        vertices = np.asarray(mesh.vertices, dtype=float)
        faces = np.asarray(mesh.faces, dtype=int)
        return go.Mesh3d(
            x=vertices[:, 0],
            y=vertices[:, 1],
            z=vertices[:, 2],
            i=faces[:, 0],
            j=faces[:, 1],
            k=faces[:, 2],
            color=f"rgb({rgb[0]},{rgb[1]},{rgb[2]})",
            opacity=opacity,
            name=name,
            hoverinfo="name",
            flatshading=False,
        )

    def mesh_frame_trace(self, mesh: pv.PolyData, transform: np.ndarray) -> go.Mesh3d:
        vertices = self.transform_points(np.asarray(mesh.points, dtype=float), transform)
        return go.Mesh3d(x=vertices[:, 0], y=vertices[:, 1], z=vertices[:, 2])

    def path_marker_trace(self, frame: np.ndarray) -> go.Scatter3d:
        origin = frame[:3, 3]
        return go.Scatter3d(
            x=[origin[0]],
            y=[origin[1]],
            z=[origin[2]],
            mode="markers",
            marker=dict(size=7, color="yellow"),
            name="Current path point",
            customdata=[self.frame_customdata("Current path point", frame)],
            hovertemplate=self.pose_hover_template("Current path point"),
        )

    def axis_traces(self, transform: np.ndarray, length: float, prefix: str) -> list[go.Scatter3d]:
        origin = transform[:3, 3]
        axes = (
            ("X", transform[:3, 0], "red"),
            ("Y", transform[:3, 1], "green"),
            ("Z", transform[:3, 2], "blue"),
        )
        traces = []
        for suffix, direction, color in axes:
            end = origin + direction * length
            is_x_axis = suffix == "X"
            traces.append(
                go.Scatter3d(
                    x=[origin[0], end[0]],
                    y=[origin[1], end[1]],
                    z=[origin[2], end[2]],
                    mode="lines+markers" if is_x_axis else "lines",
                    line=dict(color=color, width=FRAME_AXIS_LINE_WIDTH),
                    marker=dict(size=[FRAME_AXIS_MARKER_SIZE + 2, 0], color=color),
                    name=f"{prefix} {suffix}",
                    customdata=[self.frame_customdata(prefix, transform), self.frame_customdata(prefix, transform)],
                    hovertemplate=self.pose_hover_template(f"{prefix} {suffix}"),
                    showlegend=False,
                )
            )
        return traces

    def axis_frame_traces(self, transform: np.ndarray, length: float) -> list[go.Scatter3d]:
        origin = transform[:3, 3]
        traces = []
        for suffix, direction, color in (
            ("X", transform[:3, 0], "red"),
            ("Y", transform[:3, 1], "green"),
            ("Z", transform[:3, 2], "blue"),
        ):
            end = origin + direction * length
            is_x_axis = suffix == "X"
            traces.append(
                go.Scatter3d(
                    x=[origin[0], end[0]],
                    y=[origin[1], end[1]],
                    z=[origin[2], end[2]],
                    mode="lines+markers" if is_x_axis else "lines",
                    line=dict(color=color, width=FRAME_AXIS_LINE_WIDTH),
                    marker=dict(size=[FRAME_AXIS_MARKER_SIZE + 2, 0], color=color),
                    name=f"Frame {suffix}",
                    customdata=[self.frame_customdata("Animated frame", transform), self.frame_customdata("Animated frame", transform)],
                    hovertemplate=self.pose_hover_template(f"Frame {suffix}"),
                )
            )
        return traces

    def path_point_customdata(self, points: np.ndarray) -> list[list[object]]:
        data = []
        for index, point in enumerate(points):
            data.append([f"Path point {index}", point[0], point[1], point[2], 0.0, 0.0, 0.0])
        return data

    def frame_customdata(self, label: str, frame: np.ndarray) -> list[object]:
        xyz = frame[:3, 3]
        abc = self.frame_abc_deg(frame)
        return [label, xyz[0], xyz[1], xyz[2], abc[0], abc[1], abc[2]]

    def frame_abc_deg(self, frame: np.ndarray) -> np.ndarray:
        rotation = frame[:3, :3]
        b = np.arcsin(np.clip(-rotation[2, 0], -1.0, 1.0))
        cosine_b = float(np.cos(b))
        if abs(cosine_b) > 1e-9:
            a = np.arctan2(rotation[1, 0], rotation[0, 0])
            c = np.arctan2(rotation[2, 1], rotation[2, 2])
        else:
            a = np.arctan2(-rotation[0, 1], rotation[1, 1])
            c = 0.0
        return np.degrees([a, b, c])

    def pose_hover_template(self, fallback_label: str) -> str:
        return (
            f"<b>{fallback_label}</b><br>"
            "Name: %{customdata[0]}<br>"
            "X: %{customdata[1]:.2f} mm<br>"
            "Y: %{customdata[2]:.2f} mm<br>"
            "Z: %{customdata[3]:.2f} mm<br>"
            "A: %{customdata[4]:.2f} deg<br>"
            "B: %{customdata[5]:.2f} deg<br>"
            "C: %{customdata[6]:.2f} deg"
            "<extra></extra>"
        )

    def click_readout_script(self) -> str:
        template = Template(CLICK_READOUT_SCRIPT.read_text(encoding="utf-8"))
        x, y, z, a, b, c = (float(value) for value in WORKOBJECT_XYZABC)
        return template.safe_substitute(
            workobject_x=x,
            workobject_y=y,
            workobject_z=z,
            workobject_a=a,
            workobject_b=b,
            workobject_c=c,
        )

    def floor_trace(self) -> go.Mesh3d:
        vertices = np.array(
            [
                [-450.0, -650.0, -20.0],
                [1450.0, -650.0, -20.0],
                [1450.0, 650.0, -20.0],
                [-450.0, 650.0, -20.0],
            ],
            dtype=float,
        )
        return go.Mesh3d(
            x=vertices[:, 0],
            y=vertices[:, 1],
            z=vertices[:, 2],
            i=[0, 0],
            j=[1, 2],
            k=[2, 3],
            color="rgb(185,185,185)",
            opacity=0.55,
            name="Floor",
            hoverinfo="name",
        )

    def playback_buttons(self) -> dict:
        return dict(
            type="buttons",
            direction="left",
            x=0.02,
            y=0.98,
            buttons=[
                dict(
                    label="Play",
                    method="animate",
                    args=[
                        None,
                        dict(
                            frame=dict(duration=self.animation_frame_ms, redraw=True),
                            transition=dict(duration=0),
                            fromcurrent=True,
                            mode="immediate",
                        ),
                    ],
                ),
                dict(
                    label="Pause",
                    method="animate",
                    args=[
                        [None],
                        dict(frame=dict(duration=0, redraw=False), transition=dict(duration=0), mode="immediate"),
                    ],
                ),
            ],
        )

    def frame_slider(self) -> dict:
        steps = []
        for index in range(self.animation_frames):
            steps.append(
                dict(
                    label=str(index),
                    method="animate",
                    args=[
                        [str(index)],
                        dict(frame=dict(duration=0, redraw=True), transition=dict(duration=0), mode="immediate"),
                    ],
                )
            )
        return dict(active=0, currentvalue=dict(prefix="Frame "), pad=dict(t=35), steps=steps)

    def transform_points(self, points: np.ndarray, transform: np.ndarray) -> np.ndarray:
        homogeneous = np.column_stack((points, np.ones(len(points))))
        return (transform @ homogeneous.T).T[:, :3]


def build_simulation(
    robot_model: RobotModel,
    workobject_xyzabc: np.ndarray = WORKOBJECT_XYZABC,
    seed_face_index: int = LIVE_RECOMPUTE_SEED_FACE,
    manual_path_points: np.ndarray | None = None,
) -> tuple[WorkObjectModel, SurfaceSelection, SurfacePath, RobotHtmlSimulator]:
    workobject = WorkObjectModel(WORKOBJECT_STL, xyzabc=np.asarray(workobject_xyzabc, dtype=float))
    selector = SurfaceSelector(workobject)
    face_indices = selector.connected_surface_faces(seed_face_index)
    selection = SurfaceSelection(seed_face_index, face_indices)
    surface_path = SurfacePath(workobject, selection, manual_points=manual_path_points)
    simulator = RobotHtmlSimulator(robot_model, HTML_OUTPUT, workobject, surface_path)
    return workobject, selection, surface_path, simulator


def figure_payload(simulator: RobotHtmlSimulator) -> dict:
    figure_json = json.loads(pio.to_json(simulator.figure(), validate=False))
    figure_json["config"] = dict(scrollZoom=True, responsive=True, displaylogo=False)
    return figure_json


class LiveSimulationServer:
    def __init__(
        self,
        robot_model: RobotModel,
        output_path: Path,
        seed_face_index: int,
        host: str = LIVE_SERVER_HOST,
        port: int = LIVE_SERVER_PORT,
    ):
        self.robot_model = robot_model
        self.output_path = output_path.resolve()
        self.seed_face_index = int(seed_face_index)
        self.host = host
        self.port = port
        self.server: ThreadingHTTPServer | None = None

    def serve(self) -> None:
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, _format, *args) -> None:
                return

            def do_GET(self) -> None:
                parsed_path = unquote(urlparse(self.path).path)
                if parsed_path in ("", "/"):
                    self.send_html(owner.output_path)
                    return
                requested = (OUTPUT_DIR / parsed_path.lstrip("/")).resolve()
                if requested == owner.output_path or requested.is_file() and OUTPUT_DIR in requested.parents:
                    self.send_file(requested)
                    return
                self.send_error(404, "File not found")

            def do_POST(self) -> None:
                if urlparse(self.path).path != "/compute":
                    self.send_error(404, "Endpoint not found")
                    return
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    raw_body = self.rfile.read(length)
                    payload = json.loads(raw_body.decode("utf-8"))
                    xyzabc = np.asarray(payload.get("xyzabc"), dtype=float)
                    if xyzabc.shape != (6,):
                        raise ValueError("xyzabc must contain six values: X, Y, Z, A, B, C.")
                    raw_drawn_path = payload.get("drawn_path")
                    manual_path_points = None
                    if raw_drawn_path:
                        manual_path_points = np.asarray(raw_drawn_path, dtype=float)
                        if manual_path_points.ndim != 2 or manual_path_points.shape[1] != 3:
                            raise ValueError("drawn_path must be a list of XYZ points.")
                        if len(manual_path_points) < 2:
                            raise ValueError("Draw at least two points before computing a robot path.")
                    _workobject, selection, surface_path, simulator = build_simulation(
                        owner.robot_model,
                        xyzabc,
                        owner.seed_face_index,
                        manual_path_points,
                    )
                    response = dict(
                        ok=True,
                        figure=figure_payload(simulator),
                        selected_faces=int(len(selection.face_indices)),
                        path_frames=int(len(surface_path.frames)),
                        animation_frames=int(simulator.animation_frames),
                        path_source="drawn" if manual_path_points is not None else "scanline",
                    )
                    self.send_json(200, response)
                except Exception as exc:
                    self.send_json(500, dict(ok=False, error=str(exc)))

            def send_html(self, path: Path) -> None:
                self.send_file(path, content_type="text/html; charset=utf-8")

            def send_file(self, path: Path, content_type: str | None = None) -> None:
                data = path.read_bytes()
                mime_type = content_type or mimetypes.guess_type(path.name)[0] or "application/octet-stream"
                self.send_response(200)
                self.send_header("Content-Type", mime_type)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def send_json(self, status: int, payload: dict) -> None:
                data = json.dumps(payload).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

        self.server = ThreadingHTTPServer((self.host, self.port), Handler)
        url = f"http://{self.host}:{self.port}/"
        print(f"Live simulation server running at: {url}")
        if AUTO_OPEN_HTML:
            os.startfile(url)
        try:
            self.server.serve_forever()
        except KeyboardInterrupt:
            print("Live simulation server stopped.")


def main() -> None:
    print(f"WCS XYZABC: {WCS_XYZABC}")
    print(f"Workobject XYZABC relative to WCS: {WORKOBJECT_XYZABC}")
    print(f"TCP XYZABC from tool mount: {TCP_XYZABC_FROM_TOOL_MOUNT}")
    print(f"TCP XYZABC from path:   {TCP_XYZABC_FROM_PATH}")

    robot_model = RobotModel(ROBOT_URDF, ROBOT_HOME_Q_DEG, ROBOT_TARGET_Q_DEG)
    workobject = WorkObjectModel(WORKOBJECT_STL)
    selection = SurfaceSelector(workobject).select()
    surface_path = SurfacePath(workobject, selection)

    print(f"Selected STL surface faces: {len(selection.face_indices)}")
    print(f"Generated surface path frames: {len(surface_path.frames)}")

    simulator = RobotHtmlSimulator(robot_model, HTML_OUTPUT, workobject, surface_path)
    output_path = simulator.write()
    print(f"HTML viewer written to: {output_path}")
    LiveSimulationServer(robot_model, output_path, selection.seed_face_index).serve()


if __name__ == "__main__":
    main()

