from __future__ import annotations

import hashlib
import json
import mimetypes
import os
import secrets
import sys
import tempfile
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

import numpy as np
import plotly.io as pio
import pyvista as pv

APP_DIR = Path(__file__).resolve().parent
SLICING_DIR = APP_DIR.parent
WEB_DIR = APP_DIR / "web"
sys.path.insert(0, str(SLICING_DIR))

from robot_path_planner import Robot6DOFPathplanning as robot_sim

HTML_PATH = WEB_DIR / "index.html"
HOST = "127.0.0.1"
PORT = 8770
MM_PER_INCH = 25.4
ROBOT_LINKS = (
    "base_link",
    "link_1",
    "link_2",
    "link_3",
    "link_4",
    "link_5",
    "link_6",
    "flange",
    "tool0",
    "fronius_mtb500i",
    "welding_tcp",
)
DEFAULT_FEED_MM_MIN = 1000.0
DEFAULT_WELDING_CLEARANCE_MM = 3.0
DEFAULT_WELDING_STANDOFF_MM = 2.0
MAX_WELDING_CLEARANCE_MM = 25.0
MAX_WELDING_STANDOFF_MM = 15.0
WELDING_CONTACT_TIP_RADIUS_MM = 2.0
WELDING_ENVELOPE_SLICES = 40
WELDING_SWEEP_LINEAR_STEP_MM = 5.0
WELDING_SWEEP_ANGULAR_STEP_DEG = 5.0
WELDING_TIP_PENETRATION_TOLERANCE_MM = 0.05
WELDING_YAW_CANDIDATES_DEG = (
    0.0,
    30.0,
    -30.0,
    60.0,
    -60.0,
    90.0,
    -90.0,
    120.0,
    -120.0,
    150.0,
    -150.0,
    180.0,
)
AUTO_OPEN_BROWSER = os.environ.get("CNC_AUTO_OPEN_BROWSER", "1") not in {"0", "false", "False"}
MAX_UPLOAD_BYTES = 64 * 1024 * 1024
MAX_WORKPIECE_TRIANGLES = 120_000
MAX_SELECTABLE_WELD_EDGES = 750
MAX_WELD_EDGE_POINTS = 256
MAX_STEP_EDGES_TO_SAMPLE = 5_000
STL_FEATURE_EDGE_ANGLE_DEG = 30.0
WORKSTATION_PLAYBACK_FRAMES = 90
SUPPORTED_WORKPIECE_EXTENSIONS = {".step", ".stp", ".stl"}


def pose_to_frame_mm(
    pose: np.ndarray,
    unit_mode: str,
    use_program_orientation: bool = False,
) -> np.ndarray:
    pose_mm = np.asarray(pose, dtype=float).copy()
    if unit_mode == "imperial":
        pose_mm[:3] *= MM_PER_INCH
    if use_program_orientation:
        return robot_sim.xyzabc_frame_mm(pose_mm)
    return robot_sim.outward_tcp_frame_mm(pose_mm[:3])


def convert_point_from_mm(point: np.ndarray, unit_mode: str) -> list[float]:
    values = np.asarray(point, dtype=float).copy()
    if unit_mode == "imperial":
        values /= MM_PER_INCH
    return [float(value) for value in values]


def frame_xyzabc(frame: np.ndarray, unit_mode: str = "metric") -> list[float]:
    rotation = np.asarray(frame, dtype=float)[:3, :3]
    b = np.arcsin(np.clip(-rotation[2, 0], -1.0, 1.0))
    if abs(float(np.cos(b))) > 1e-9:
        a = np.arctan2(rotation[1, 0], rotation[0, 0])
        c = np.arctan2(rotation[2, 1], rotation[2, 2])
    else:
        a = np.arctan2(-rotation[0, 1], rotation[1, 1])
        c = 0.0
    xyz = convert_point_from_mm(np.asarray(frame, dtype=float)[:3, 3], unit_mode)
    return xyz + [float(value) for value in np.degrees([a, b, c])]


@dataclass(frozen=True)
class WeldEdge:
    edge_id: str
    points_mm: np.ndarray
    normals: np.ndarray
    length_mm: float
    kind: str
    closed: bool = False


@dataclass(frozen=True)
class WorkpieceMesh:
    asset_id: str
    filename: str
    vertices_mm: np.ndarray
    faces: np.ndarray
    size_mm: np.ndarray
    weld_edges: tuple[WeldEdge, ...] = ()
    weld_edge_count_total: int = 0


@dataclass(frozen=True)
class WeldingTorchEnvelope:
    centers_tcp_mm: np.ndarray
    radii_mm: np.ndarray


class WeldingCollisionError(ValueError):
    pass


class ComputationCancelled(RuntimeError):
    """Raised cooperatively when the user stops an active computation."""


def validate_compute_id(compute_id: object) -> str:
    if (
        not isinstance(compute_id, str)
        or not compute_id.strip()
        or len(compute_id) > 128
    ):
        raise ValueError(
            "computeId must be a non-empty string no longer than 128 characters."
        )
    return compute_id


@dataclass
class ComputeCancellation:
    compute_id: str
    stage: str
    cancel_event: threading.Event = field(default_factory=threading.Event)
    done_event: threading.Event = field(default_factory=threading.Event)

    def checkpoint(self) -> None:
        if self.cancel_event.is_set():
            raise ComputationCancelled("Compute cancelled by the user.")


class ComputeRegistry:
    """Tracks active stages and retains short-lived run cancellation signals."""

    CANCEL_TOMBSTONE_SECONDS = 120.0

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._active: dict[str, ComputeCancellation] = {}
        self._cancelled_until: dict[str, float] = {}

    def _prune_cancelled_locked(self, now: float) -> None:
        expired = [
            compute_id
            for compute_id, expires_at in self._cancelled_until.items()
            if expires_at <= now
        ]
        for compute_id in expired:
            self._cancelled_until.pop(compute_id, None)

    @contextmanager
    def stage(self, compute_id: object, stage: str):
        normalized_id = validate_compute_id(compute_id)
        cancellation = ComputeCancellation(normalized_id, stage)
        with self._lock:
            now = time.monotonic()
            self._prune_cancelled_locked(now)
            current = self._active.get(normalized_id)
            if current is not None and not current.done_event.is_set():
                raise RuntimeError(
                    f"Compute {normalized_id!r} already has an active stage."
                )
            if normalized_id in self._cancelled_until:
                cancellation.cancel_event.set()
            self._active[normalized_id] = cancellation
        try:
            cancellation.checkpoint()
            yield cancellation
        finally:
            cancellation.done_event.set()
            with self._lock:
                if self._active.get(normalized_id) is cancellation:
                    self._active.pop(normalized_id, None)

    def cancel(self, compute_id: object, wait_seconds: float = 1.0) -> dict:
        normalized_id = validate_compute_id(compute_id)
        with self._lock:
            now = time.monotonic()
            self._prune_cancelled_locked(now)
            self._cancelled_until[normalized_id] = now + self.CANCEL_TOMBSTONE_SECONDS
            cancellation = self._active.get(normalized_id)
        if cancellation is None:
            # Stop is intentionally idempotent. Retaining the cancellation
            # signal also closes the race between the CAD and IK stages.
            return {"found": False, "stopped": True, "stage": None}
        cancellation.cancel_event.set()
        stopped = cancellation.done_event.wait(max(0.0, float(wait_seconds)))
        return {
            "found": True,
            "stopped": bool(stopped),
            "stage": cancellation.stage,
        }

    def active_count(self) -> int:
        with self._lock:
            return len(self._active)


COMPUTATIONS = ComputeRegistry()


@lru_cache(maxsize=1)
def welding_torch_envelope() -> WeldingTorchEnvelope:
    import trimesh

    model = robot_sim.RobotModel(
        robot_sim.ROBOT_URDF,
        robot_sim.ROBOT_HOME_Q_DEG,
        robot_sim.ROBOT_TARGET_Q_DEG,
    )
    visual_path = next(
        (
            mesh_path
            for link_name, mesh_path, _color in model.visual_links()
            if link_name == robot_sim.TOOL_LINK
        ),
        None,
    )
    if visual_path is None:
        raise ValueError("The welding torch visual mesh is unavailable for collision checking.")

    torch_mesh = trimesh.load(visual_path, force="mesh", process=False)
    tool_vertices_mm = np.asarray(torch_mesh.vertices, dtype=float) * robot_sim.MM_PER_METER
    tool_frame = model.fk_mm(model.home_q, robot_sim.TOOL_LINK)
    tcp_frame = model.tcp_frame_mm(model.home_q)
    tcp_from_tool = np.linalg.inv(tool_frame) @ tcp_frame
    tool_from_tcp = np.linalg.inv(tcp_from_tool)
    tcp_vertices_mm = (
        tool_vertices_mm @ tool_from_tcp[:3, :3].T + tool_from_tcp[:3, 3]
    )

    body_mask = np.linalg.norm(tcp_vertices_mm, axis=1) >= WELDING_CONTACT_TIP_RADIUS_MM
    tool_vertices_mm = tool_vertices_mm[body_mask]
    tcp_vertices_mm = tcp_vertices_mm[body_mask]
    if not len(tcp_vertices_mm):
        raise ValueError("The welding torch mesh contains no collision geometry.")

    slice_values = tool_vertices_mm[:, 2]
    slice_edges = np.linspace(
        float(np.min(slice_values)),
        float(np.max(slice_values)),
        WELDING_ENVELOPE_SLICES + 1,
    )
    centers: list[np.ndarray] = []
    radii: list[float] = []
    for index in range(WELDING_ENVELOPE_SLICES):
        upper_comparison = (
            slice_values <= slice_edges[index + 1]
            if index == WELDING_ENVELOPE_SLICES - 1
            else slice_values < slice_edges[index + 1]
        )
        points = tcp_vertices_mm[
            (slice_values >= slice_edges[index]) & upper_comparison
        ]
        if not len(points):
            continue
        center = (np.min(points, axis=0) + np.max(points, axis=0)) * 0.5
        centers.append(center)
        radii.append(float(np.max(np.linalg.norm(points - center, axis=1))))

    return WeldingTorchEnvelope(
        centers_tcp_mm=np.asarray(centers, dtype=float),
        radii_mm=np.asarray(radii, dtype=float),
    )


class WorkpieceStore:
    def __init__(self) -> None:
        self.assets: dict[str, WorkpieceMesh] = {}
        self.lock = threading.Lock()

    def import_file(self, filename: str, data: bytes) -> WorkpieceMesh:
        safe_name = Path(filename).name.strip()
        extension = Path(safe_name).suffix.lower()
        if extension not in SUPPORTED_WORKPIECE_EXTENSIONS:
            raise ValueError("Workpiece must be a STEP, STP, or STL file.")
        if not data:
            raise ValueError("The uploaded workpiece file is empty.")
        if len(data) > MAX_UPLOAD_BYTES:
            raise ValueError("Workpiece files are limited to 64 MB.")

        with tempfile.NamedTemporaryFile(suffix=extension, delete=False) as temporary_file:
            temporary_file.write(data)
            temporary_path = Path(temporary_file.name)
        try:
            step_edge_points: list[np.ndarray] = []
            step_edge_count_total = 0
            if extension == ".stl":
                vertices, faces = self.validate_mesh(
                    *self.tessellate_stl(temporary_path)
                )
            else:
                shape = self.read_step_shape(temporary_path)
                vertices, faces = self.validate_mesh(
                    *self.tessellate_step_shape(shape)
                )
                step_edge_points, step_edge_count_total = self.sample_step_edges(shape)
        finally:
            temporary_path.unlink(missing_ok=True)

        minimum = vertices.min(axis=0)
        maximum = vertices.max(axis=0)
        center = (minimum + maximum) * 0.5
        vertices = vertices - center
        if step_edge_points:
            weld_edges, finalized_edge_count = self.make_step_weld_edges(
                vertices,
                faces,
                [points - center for points in step_edge_points],
            )
            weld_edge_count_total = max(step_edge_count_total, finalized_edge_count)
        else:
            weld_edges, weld_edge_count_total = self.extract_mesh_weld_edges(
                vertices,
                faces,
            )
        asset = WorkpieceMesh(
            asset_id=secrets.token_urlsafe(12),
            filename=safe_name,
            vertices_mm=vertices,
            faces=faces,
            size_mm=maximum - minimum,
            weld_edges=weld_edges,
            weld_edge_count_total=weld_edge_count_total,
        )
        with self.lock:
            self.assets[asset.asset_id] = asset
            while len(self.assets) > 8:
                self.assets.pop(next(iter(self.assets)))
        return asset

    def tessellate(self, path: Path, extension: str) -> tuple[np.ndarray, np.ndarray]:
        if extension == ".stl":
            vertices, faces = self.tessellate_stl(path)
        else:
            vertices, faces = self.tessellate_step(path)
        return self.validate_mesh(vertices, faces)

    def tessellate_stl(self, path: Path) -> tuple[np.ndarray, np.ndarray]:
        import trimesh

        try:
            mesh = trimesh.load(path, force="mesh", process=False)
        except Exception as exc:
            raise ValueError(f"STL could not be read: {exc}") from exc
        if not isinstance(mesh, trimesh.Trimesh):
            raise ValueError("STL contains no mesh geometry.")
        return np.asarray(mesh.vertices, dtype=float), np.asarray(mesh.faces, dtype=int)

    def read_step_shape(self, path: Path):
        try:
            from OCP.IFSelect import IFSelect_RetDone
            from OCP.STEPControl import STEPControl_Reader
        except ImportError as exc:
            raise ValueError(
                "STEP support is unavailable. Install the dependencies from requirements.txt."
            ) from exc

        try:
            reader = STEPControl_Reader()
            if reader.ReadFile(str(path)) != IFSelect_RetDone:
                raise ValueError("OpenCascade rejected the STEP file.")
            for root_index in range(1, reader.NbRootsForTransfer() + 1):
                reader.TransferRoot(root_index)
            shape = reader.OneShape()
        except Exception as exc:
            raise ValueError(f"STEP could not be read: {exc}") from exc
        if shape.IsNull():
            raise ValueError("STEP contains no solid or surface geometry.")
        return shape

    def tessellate_step(self, path: Path) -> tuple[np.ndarray, np.ndarray]:
        return self.tessellate_step_shape(self.read_step_shape(path))

    def tessellate_step_shape(self, shape) -> tuple[np.ndarray, np.ndarray]:
        try:
            from OCP.BRep import BRep_Tool
            from OCP.BRepMesh import BRepMesh_IncrementalMesh
            from OCP.TopAbs import TopAbs_Orientation, TopAbs_ShapeEnum
            from OCP.TopExp import TopExp_Explorer
            from OCP.TopLoc import TopLoc_Location
            from OCP.TopoDS import TopoDS
        except ImportError as exc:
            raise ValueError(
                "STEP support is unavailable. Install the dependencies from requirements.txt."
            ) from exc

        vertices: list[tuple[float, float, float]] = []
        faces: list[tuple[int, int, int]] = []
        try:
            mesher = BRepMesh_IncrementalMesh(shape, 0.35, True, 0.1)
            mesher.Perform()
            explorer = TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE)
            while explorer.More():
                face = TopoDS.Face_s(explorer.Current())
                location = TopLoc_Location()
                triangulation = BRep_Tool.Triangulation_s(face, location)
                explorer.Next()
                if triangulation is None or triangulation.NbNodes() == 0:
                    continue
                transformation = location.Transformation()
                vertex_offset = len(vertices)
                vertices.extend(
                    (
                        transformed.X(),
                        transformed.Y(),
                        transformed.Z(),
                    )
                    for transformed in (
                        triangulation.Node(index).Transformed(transformation)
                        for index in range(1, triangulation.NbNodes() + 1)
                    )
                )
                reverse = (
                    face.Orientation() == TopAbs_Orientation.TopAbs_REVERSED
                )
                for triangle in triangulation.Triangles():
                    first = triangle.Value(1) + vertex_offset - 1
                    second = triangle.Value(2) + vertex_offset - 1
                    third = triangle.Value(3) + vertex_offset - 1
                    faces.append(
                        (first, third, second) if reverse else (first, second, third)
                    )
        except Exception as exc:
            raise ValueError(f"STEP tessellation failed: {exc}") from exc
        if not vertices or not faces:
            raise ValueError("STEP contains no tessellatable faces.")
        return np.asarray(vertices, dtype=float), np.asarray(faces, dtype=int)

    def sample_step_edges(self, shape) -> tuple[list[np.ndarray], int]:
        """Return de-duplicated OpenCascade topology edges as sampled polylines."""
        try:
            from OCP.BRepAdaptor import BRepAdaptor_Curve
            from OCP.GCPnts import GCPnts_QuasiUniformDeflection
            from OCP.TopAbs import TopAbs_ShapeEnum
            from OCP.TopExp import TopExp
            from OCP.TopTools import TopTools_IndexedMapOfShape
            from OCP.TopoDS import TopoDS
        except ImportError:
            return [], 0

        edge_map = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(shape, TopAbs_ShapeEnum.TopAbs_EDGE, edge_map)
        total_edge_count = int(edge_map.Extent())
        unique_edges = [
            TopoDS.Edge_s(edge_map.FindKey(index))
            for index in range(1, min(total_edge_count, MAX_STEP_EDGES_TO_SAMPLE) + 1)
        ]

        sampled_edges: list[np.ndarray] = []
        for edge in unique_edges:
            try:
                curve = BRepAdaptor_Curve(edge)
            except Exception:
                continue
            try:
                sampler = GCPnts_QuasiUniformDeflection(curve, 0.2)
                if sampler.IsDone() and sampler.NbPoints() >= 2:
                    points = np.asarray(
                        [
                            [
                                sampler.Value(index).X(),
                                sampler.Value(index).Y(),
                                sampler.Value(index).Z(),
                            ]
                            for index in range(1, sampler.NbPoints() + 1)
                        ],
                        dtype=float,
                    )
                else:
                    raise ValueError("OpenCascade did not sample the edge.")
            except Exception:
                try:
                    points = np.asarray(
                        [
                            [
                                curve.Value(parameter).X(),
                                curve.Value(parameter).Y(),
                                curve.Value(parameter).Z(),
                            ]
                            for parameter in (
                                curve.FirstParameter(),
                                curve.LastParameter(),
                            )
                        ],
                        dtype=float,
                    )
                except Exception:
                    continue
            if len(points) >= 2 and np.all(np.isfinite(points)):
                sampled_edges.append(points)
        return sampled_edges, total_edge_count

    def make_step_weld_edges(
        self,
        vertices: np.ndarray,
        faces: np.ndarray,
        edge_points: list[np.ndarray],
    ) -> tuple[tuple[WeldEdge, ...], int]:
        records = []
        for points in edge_points:
            normals = self.nearest_vertex_normals(vertices, faces, points)
            tolerance = max(float(np.ptp(vertices, axis=0).max()) * 1e-6, 1e-7)
            closed = float(np.linalg.norm(points[0] - points[-1])) <= tolerance
            normals = self.project_normals_perpendicular_to_edge(
                points,
                normals,
                closed,
            )
            records.append((points, normals, "cad", closed))
        return self.finalize_weld_edges(records)

    def extract_mesh_weld_edges(
        self,
        vertices: np.ndarray,
        faces: np.ndarray,
    ) -> tuple[tuple[WeldEdge, ...], int]:
        """Extract STL boundary and sharp edges while excluding face diagonals."""
        import trimesh

        mesh = trimesh.Trimesh(vertices=vertices.copy(), faces=faces.copy(), process=False)
        if mesh.is_watertight:
            mesh.fix_normals()
        face_normals = np.asarray(mesh.face_normals, dtype=float)
        directed_edges = np.vstack(
            (faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]])
        )
        owning_faces = np.tile(np.arange(len(faces), dtype=int), 3)
        sorted_edges = np.sort(directed_edges, axis=1)
        unique_edges, inverse, counts = np.unique(
            sorted_edges,
            axis=0,
            return_inverse=True,
            return_counts=True,
        )
        grouped_order = np.argsort(inverse, kind="stable")
        grouped_offsets = np.concatenate(([0], np.cumsum(counts)))
        sharp_cosine = float(np.cos(np.radians(STL_FEATURE_EDGE_ANGLE_DEG)))
        segments: list[tuple[int, int, np.ndarray, str]] = []
        for edge_index, (first_vertex, second_vertex) in enumerate(unique_edges):
            occurrence_indices = grouped_order[
                grouped_offsets[edge_index] : grouped_offsets[edge_index + 1]
            ]
            incident_faces = owning_faces[occurrence_indices]
            if len(incident_faces) == 1:
                kind = "boundary"
            elif len(incident_faces) == 2:
                dot = float(
                    np.clip(
                        np.dot(
                            face_normals[int(incident_faces[0])],
                            face_normals[int(incident_faces[1])],
                        ),
                        -1.0,
                        1.0,
                    )
                )
                if dot > sharp_cosine:
                    continue
                kind = "sharp"
            else:
                # A non-manifold mesh edge does not have one unambiguous
                # outward approach direction, so it is unsafe as a weld seam.
                continue

            normal = np.sum(face_normals[incident_faces], axis=0)
            normal_length = float(np.linalg.norm(normal))
            if normal_length < 1e-12:
                normal = face_normals[int(incident_faces[0])]
            else:
                normal = normal / normal_length
            segments.append(
                (int(first_vertex), int(second_vertex), np.asarray(normal), kind)
            )

        records = self.chain_mesh_edge_segments(vertices, segments)
        return self.finalize_weld_edges(records)

    def chain_mesh_edge_segments(
        self,
        vertices: np.ndarray,
        segments: list[tuple[int, int, np.ndarray, str]],
    ) -> list[tuple[np.ndarray, np.ndarray, str, bool]]:
        records: list[tuple[np.ndarray, np.ndarray, str, bool]] = []
        for kind in ("boundary", "sharp"):
            matching = [
                index for index, segment in enumerate(segments) if segment[3] == kind
            ]
            if not matching:
                continue
            adjacency: dict[int, list[int]] = {}
            for segment_index in matching:
                first, second, _normal, _kind = segments[segment_index]
                adjacency.setdefault(first, []).append(segment_index)
                adjacency.setdefault(second, []).append(segment_index)
            for incident in adjacency.values():
                incident.sort()

            visited: set[int] = set()

            def walk(start_vertex: int, start_segment: int):
                point_indices = [start_vertex]
                segment_normals: list[np.ndarray] = []
                current_vertex = start_vertex
                current_segment = start_segment
                while current_segment not in visited:
                    visited.add(current_segment)
                    first, second, normal, _segment_kind = segments[current_segment]
                    next_vertex = second if first == current_vertex else first
                    point_indices.append(next_vertex)
                    segment_normals.append(normal)
                    if next_vertex == start_vertex:
                        break
                    candidates = [
                        candidate
                        for candidate in adjacency[next_vertex]
                        if candidate not in visited
                    ]
                    if len(adjacency[next_vertex]) != 2 or not candidates:
                        break
                    current_vertex = next_vertex
                    current_segment = candidates[0]

                points = vertices[np.asarray(point_indices, dtype=int)]
                normals = np.zeros_like(points)
                for index, normal in enumerate(segment_normals):
                    normals[index] += normal
                    normals[index + 1] += normal
                closed = point_indices[0] == point_indices[-1]
                if closed and len(normals) > 1:
                    combined = normals[0] + normals[-1]
                    normals[0] = combined
                    normals[-1] = combined
                for index in range(len(normals)):
                    length = float(np.linalg.norm(normals[index]))
                    normals[index] = (
                        normals[index] / length
                        if length >= 1e-12
                        else np.array([0.0, 0.0, 1.0], dtype=float)
                    )
                return points, normals, kind, closed

            branch_vertices = sorted(
                vertex for vertex, incident in adjacency.items() if len(incident) != 2
            )
            for start_vertex in branch_vertices:
                for start_segment in adjacency[start_vertex]:
                    if start_segment not in visited:
                        records.append(walk(start_vertex, start_segment))
            for start_segment in matching:
                if start_segment in visited:
                    continue
                first, second, _normal, _kind = segments[start_segment]
                records.append(walk(min(first, second), start_segment))
        return records

    def nearest_vertex_normals(
        self,
        vertices: np.ndarray,
        faces: np.ndarray,
        points: np.ndarray,
    ) -> np.ndarray:
        import trimesh
        from scipy.spatial import cKDTree

        mesh = trimesh.Trimesh(vertices=vertices.copy(), faces=faces.copy(), process=False)
        if mesh.is_watertight:
            mesh.fix_normals()
        _distance, indices = cKDTree(vertices).query(np.asarray(points, dtype=float))
        normals = np.asarray(mesh.vertex_normals, dtype=float)[
            np.asarray(indices, dtype=int)
        ]
        lengths = np.linalg.norm(normals, axis=1)
        invalid = lengths < 1e-12
        normals[~invalid] /= lengths[~invalid, None]
        normals[invalid] = np.array([0.0, 0.0, 1.0], dtype=float)
        return normals

    @staticmethod
    def project_normals_perpendicular_to_edge(
        points: np.ndarray,
        normals: np.ndarray,
        closed: bool,
    ) -> np.ndarray:
        """Remove any seam-tangent component from edge approach normals."""
        points = np.asarray(points, dtype=float)
        projected = np.asarray(normals, dtype=float).copy()
        duplicate_endpoint = bool(
            closed
            and len(points) > 2
            and float(np.linalg.norm(points[0] - points[-1])) <= 1e-7
        )
        tangent_points = points[:-1] if duplicate_endpoint else points
        tangent_normals = projected[:-1] if duplicate_endpoint else projected
        tangents = np.empty_like(tangent_points)
        if closed and len(tangent_points) > 2:
            tangents[:] = np.roll(tangent_points, -1, axis=0) - np.roll(
                tangent_points,
                1,
                axis=0,
            )
        else:
            tangents[0] = tangent_points[1] - tangent_points[0]
            tangents[-1] = tangent_points[-1] - tangent_points[-2]
            if len(tangent_points) > 2:
                tangents[1:-1] = tangent_points[2:] - tangent_points[:-2]

        for index, tangent in enumerate(tangents):
            tangent_length = float(np.linalg.norm(tangent))
            if tangent_length < 1e-12:
                continue
            tangent = tangent / tangent_length
            normal = tangent_normals[index] - tangent * float(
                np.dot(tangent_normals[index], tangent)
            )
            normal_length = float(np.linalg.norm(normal))
            if normal_length < 1e-12:
                reference = (
                    np.array([0.0, 0.0, 1.0], dtype=float)
                    if abs(float(tangent[2])) < 0.9
                    else np.array([1.0, 0.0, 0.0], dtype=float)
                )
                normal = reference - tangent * float(np.dot(reference, tangent))
                normal_length = float(np.linalg.norm(normal))
            tangent_normals[index] = normal / max(normal_length, 1e-12)

        if duplicate_endpoint:
            projected[-1] = projected[0]
        return projected

    def finalize_weld_edges(
        self,
        records: list[tuple[np.ndarray, np.ndarray, str, bool]],
    ) -> tuple[tuple[WeldEdge, ...], int]:
        candidates: list[tuple[np.ndarray, np.ndarray, str, bool, float]] = []
        for raw_points, raw_normals, kind, closed in records:
            points = np.asarray(raw_points, dtype=float)
            normals = np.asarray(raw_normals, dtype=float)
            if points.ndim != 2 or points.shape[1] != 3 or len(points) < 2:
                continue
            keep = np.concatenate(
                ([True], np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-10)
            )
            points = points[keep]
            normals = normals[keep]
            if len(points) < 2:
                continue
            length = float(np.sum(np.linalg.norm(np.diff(points, axis=0), axis=1)))
            if not np.isfinite(length) or length <= 1e-8:
                continue
            if len(points) > MAX_WELD_EDGE_POINTS:
                points, normals = self.resample_edge_values(
                    points,
                    normals,
                    MAX_WELD_EDGE_POINTS,
                )
            if not closed and tuple(points[-1]) < tuple(points[0]):
                points = points[::-1].copy()
                normals = normals[::-1].copy()
            candidates.append((points, normals, kind, bool(closed), length))

        candidates.sort(
            key=lambda item: (
                -item[4],
                item[2],
                tuple(np.round(item[0][0], 9)),
                tuple(np.round(item[0][-1], 9)),
            )
        )
        finalized: list[WeldEdge] = []
        used_ids: dict[str, int] = {}
        for points, normals, kind, closed, length in candidates[
            :MAX_SELECTABLE_WELD_EDGES
        ]:
            base_id = self.geometry_edge_id(points, kind, closed)
            duplicate_number = used_ids.get(base_id, 0) + 1
            used_ids[base_id] = duplicate_number
            edge_id = (
                base_id if duplicate_number == 1 else f"{base_id}-{duplicate_number}"
            )
            finalized.append(
                WeldEdge(
                    edge_id=edge_id,
                    points_mm=points,
                    normals=normals,
                    length_mm=length,
                    kind=kind,
                    closed=closed,
                )
            )
        return tuple(finalized), len(candidates)

    @classmethod
    def geometry_edge_id(
        cls,
        points: np.ndarray,
        kind: str,
        closed: bool,
    ) -> str:
        sample_count = 32
        placeholder_normals = np.tile([0.0, 0.0, 1.0], (len(points), 1))
        if closed:
            sampled, _normals = cls.resample_edge_values(
                points,
                placeholder_normals,
                sample_count + 1,
            )
            quantized = np.round(sampled[:-1] * 1e5).astype(np.int64)
            forward = [tuple(row) for row in quantized]
            backward = list(reversed(forward))
            canonical = min(
                tuple(sequence[offset:] + sequence[:offset])
                for sequence in (forward, backward)
                for offset in range(sample_count)
            )
        else:
            sampled, _normals = cls.resample_edge_values(
                points,
                placeholder_normals,
                sample_count,
            )
            forward = tuple(tuple(row) for row in np.round(sampled * 1e5).astype(np.int64))
            backward = tuple(reversed(forward))
            canonical = min(forward, backward)
        digest = hashlib.sha256(
            repr((kind, bool(closed), canonical)).encode("ascii")
        ).hexdigest()[:16]
        return f"{kind}-{digest}"

    @staticmethod
    def resample_edge_values(
        points: np.ndarray,
        normals: np.ndarray,
        count: int,
    ) -> tuple[np.ndarray, np.ndarray]:
        lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        cumulative = np.concatenate(([0.0], np.cumsum(lengths)))
        samples = np.linspace(0.0, cumulative[-1], count)
        resampled_points = np.column_stack(
            [np.interp(samples, cumulative, points[:, axis]) for axis in range(3)]
        )
        resampled_normals = np.column_stack(
            [np.interp(samples, cumulative, normals[:, axis]) for axis in range(3)]
        )
        normal_lengths = np.linalg.norm(resampled_normals, axis=1)
        valid = normal_lengths >= 1e-12
        resampled_normals[valid] /= normal_lengths[valid, None]
        resampled_normals[~valid] = np.array([0.0, 0.0, 1.0], dtype=float)
        return resampled_points, resampled_normals

    def validate_mesh(
        self,
        vertices: np.ndarray,
        faces: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        vertices = np.asarray(vertices, dtype=float)
        faces = np.asarray(faces, dtype=int)
        if vertices.ndim != 2 or vertices.shape[1] != 3 or not len(vertices):
            raise ValueError("The workpiece contains no tessellated vertices.")
        if faces.ndim != 2 or faces.shape[1] != 3 or not len(faces):
            raise ValueError("The workpiece contains no triangular faces.")
        if not np.all(np.isfinite(vertices)):
            raise ValueError("The workpiece contains invalid or non-finite coordinates.")
        if np.any(faces < 0) or np.any(faces >= len(vertices)):
            raise ValueError("The workpiece contains invalid triangle indices.")

        # STL and OpenCascade tessellation commonly repeat the same vertex for
        # each adjacent face. Weld those copies so closed solids remain
        # watertight and signed collision distances can distinguish inside from
        # outside the workpiece.
        import trimesh

        mesh = trimesh.Trimesh(vertices=vertices, faces=faces, process=False)
        mesh.merge_vertices(merge_tex=True, merge_norm=True)
        vertices = np.asarray(mesh.vertices, dtype=float)
        faces = np.asarray(mesh.faces, dtype=int)

        distinct_indices = (
            (faces[:, 0] != faces[:, 1])
            & (faces[:, 1] != faces[:, 2])
            & (faces[:, 2] != faces[:, 0])
        )
        triangle_vertices = vertices[faces]
        double_areas = np.linalg.norm(
            np.cross(
                triangle_vertices[:, 1] - triangle_vertices[:, 0],
                triangle_vertices[:, 2] - triangle_vertices[:, 0],
            ),
            axis=1,
        )
        scale = max(float(np.ptp(vertices, axis=0).max()), 1.0)
        valid_faces = distinct_indices & (double_areas > scale * scale * 1e-14)
        faces = faces[valid_faces]
        if not len(faces):
            raise ValueError("The workpiece contains only degenerate triangles.")
        if len(faces) > MAX_WORKPIECE_TRIANGLES:
            raise ValueError(
                "The workpiece is too detailed; upload a model below "
                f"{MAX_WORKPIECE_TRIANGLES:,} triangles."
            )

        used_vertices, inverse = np.unique(faces.reshape(-1), return_inverse=True)
        vertices = vertices[used_vertices]
        faces = inverse.reshape((-1, 3))
        return vertices, faces

    def get(self, asset_id: str | None) -> WorkpieceMesh | None:
        if not asset_id:
            return None
        with self.lock:
            return self.assets.get(asset_id)


def automatic_stock_size_mm(asset: WorkpieceMesh) -> np.ndarray:
    allowance = max(5.0, min(20.0, float(np.max(asset.size_mm)) * 0.06))
    return asset.size_mm + allowance * 2.0


def serialize_weld_edges(asset: WorkpieceMesh) -> list[dict]:
    kind_labels = {
        "cad": "CAD edge",
        "sharp": "Sharp mesh edge",
        "boundary": "Mesh boundary",
    }
    return [
        {
            "id": edge.edge_id,
            "label": f"Edge {index + 1}",
            "kind": edge.kind,
            "kindLabel": kind_labels.get(edge.kind, "Feature edge"),
            "lengthMm": float(edge.length_mm),
            "closed": bool(edge.closed),
            "pointsMm": np.asarray(edge.points_mm, dtype=float).tolist(),
        }
        for index, edge in enumerate(asset.weld_edges)
    ]


def workpiece_preview_figure(asset: WorkpieceMesh) -> dict:
    vertices = np.asarray(asset.vertices_mm, dtype=float)
    faces = np.asarray(asset.faces, dtype=int)
    return {
        "workpieceLocalCoordinates": True,
        "data": [
            {
                "type": "mesh3d",
                "x": vertices[:, 0].tolist(),
                "y": vertices[:, 1].tolist(),
                "z": vertices[:, 2].tolist(),
                "i": faces[:, 0].tolist(),
                "j": faces[:, 1].tolist(),
                "k": faces[:, 2].tolist(),
                "color": "#8b949e",
                "opacity": 0.58,
                "flatshading": False,
                "name": f"Workpiece: {asset.filename}",
                "hovertemplate": f"{asset.filename}<extra></extra>",
                "showlegend": False,
            }
        ],
        "layout": {"scene": {"aspectmode": "data"}},
    }


def recommend_machining_tool(asset: WorkpieceMesh, operation: str) -> dict:
    positive_extents = asset.size_mm[asset.size_mm > 1e-6]
    feature_scale = float(np.min(positive_extents)) if len(positive_extents) else 10.0
    if operation == "drilling":
        tool_type = "twist_drill"
        diameter = np.clip(feature_scale * 0.12, 3.0, 12.0)
        flutes = 2
    elif operation == "carving_3d":
        tool_type = "ball_nose"
        diameter = np.clip(feature_scale * 0.08, 2.0, 10.0)
        flutes = 2
    elif operation == "clearing":
        tool_type = "flat_end_mill"
        diameter = np.clip(feature_scale * 0.18, 6.0, 20.0)
        flutes = 3
    elif operation == "contour":
        tool_type = "flat_end_mill"
        diameter = np.clip(feature_scale * 0.12, 4.0, 16.0)
        flutes = 3
    else:
        tool_type = "ball_nose" if asset.size_mm[2] > feature_scale * 1.5 else "flat_end_mill"
        diameter = np.clip(feature_scale * 0.1, 3.0, 12.0)
        flutes = 2 if tool_type == "ball_nose" else 3
    return {
        "type": tool_type,
        "diameterMm": float(round(float(diameter), 2)),
        "flutes": flutes,
        "label": {
            "twist_drill": "Twist drill",
            "ball_nose": "Ball-nose end mill",
            "flat_end_mill": "Flat end mill",
        }[tool_type],
    }


class CadToolpathPlanner:
    def __init__(
        self,
        asset: WorkpieceMesh,
        cancellation: ComputeCancellation | None = None,
    ):
        import trimesh

        self.asset = asset
        self.mesh = trimesh.Trimesh(
            vertices=asset.vertices_mm.copy(),
            faces=asset.faces.copy(),
            process=False,
        )
        self.minimum = self.mesh.bounds[0]
        self.maximum = self.mesh.bounds[1]
        self.extents = self.maximum - self.minimum
        if self.mesh.is_watertight:
            self.mesh.fix_normals()
        self.signed_collision_distance = bool(
            self.mesh.is_watertight and self.mesh.is_winding_consistent
        )
        self._collision_surface: pv.PolyData | None = None
        self._implicit_distance = None
        self.cancellation = cancellation

    def check_cancelled(self) -> None:
        if self.cancellation is not None:
            self.cancellation.checkpoint()

    def generate(
        self,
        mode: str,
        operation: str,
        point_count: int,
        passes: int,
        tool_diameter_mm: float,
        welding_clearance_mm: float = DEFAULT_WELDING_CLEARANCE_MM,
        welding_standoff_mm: float = DEFAULT_WELDING_STANDOFF_MM,
        weld_edge_id: str | None = None,
        reverse_weld_edge: bool = False,
    ) -> tuple[list[list[float]], list[str], dict | None]:
        self.check_cancelled()
        tool_diameter_mm = float(tool_diameter_mm)
        if mode != "welding" and (
            not np.isfinite(tool_diameter_mm) or tool_diameter_mm <= 0.0
        ):
            raise ValueError("Tool diameter must be greater than zero.")
        point_count = int(np.clip(point_count, 8, 1000))
        if mode == "welding":
            point_count = max(32, point_count)
        passes = int(np.clip(passes, 1, 30))
        warnings: list[str] = []
        if mode == "welding":
            frames, collision_report, welding_warnings = self.welding_path(
                operation,
                point_count,
                welding_clearance_mm,
                welding_standoff_mm,
                weld_edge_id,
                reverse_weld_edge,
            )
            warnings.extend(welding_warnings)
            poses = [frame_xyzabc(frame) for frame in frames]
        elif operation == "drilling":
            samples = self.drilling_cycle(passes, max(2.0, tool_diameter_mm))
        elif operation == "contour":
            samples = [
                (point, np.array([0.0, 0.0, 1.0], dtype=float))
                for point, _normal in self.section_samples(point_count, 0.12)
            ]
        elif operation == "clearing":
            samples = self.clearing_path(point_count, passes, tool_diameter_mm)
            warnings.append("Clearing is a geometric roughing preview; verify collisions before robot execution.")
        else:
            samples = [
                (point, np.array([0.0, 0.0, 1.0], dtype=float))
                for point, _normal in self.surface_raster(point_count, passes)
            ]
            if operation == "carving_3d":
                samples = [
                    (point + normal * max(0.2, tool_diameter_mm * 0.04), normal)
                    for point, normal in samples
                ]
                warnings.append(
                    "3D carving uses a top-projected height map; undercuts require an additional indexed setup."
                )
        if mode != "welding":
            self.check_cancelled()
            poses = [self.pose_from_surface(point, normal) for point, normal in samples]
            collision_report = None
        self.check_cancelled()
        if len(poses) < 2:
            raise ValueError("The selected strategy could not generate a path on this workpiece.")
        return poses, warnings, collision_report

    def welding_path(
        self,
        operation: str,
        count: int,
        clearance_mm: float,
        standoff_mm: float,
        weld_edge_id: str | None = None,
        reverse_weld_edge: bool = False,
    ) -> tuple[list[np.ndarray], dict, list[str]]:
        clearance_mm = float(clearance_mm)
        standoff_mm = float(standoff_mm)
        if not np.isfinite(clearance_mm) or not 0.0 <= clearance_mm <= MAX_WELDING_CLEARANCE_MM:
            raise ValueError(
                f"Torch clearance must be between 0 and {MAX_WELDING_CLEARANCE_MM:g} mm."
            )
        if not np.isfinite(standoff_mm) or not 0.0 <= standoff_mm <= MAX_WELDING_STANDOFF_MM:
            raise ValueError(
                f"Welding TCP standoff must be between 0 and {MAX_WELDING_STANDOFF_MM:g} mm."
            )

        if operation == "seam_edge":
            edge, samples = self.selected_weld_edge_samples(
                weld_edge_id,
                count,
                reverse_weld_edge,
            )
            frames, report = self.collision_safe_welding_frames(
                samples,
                clearance_mm,
                standoff_mm,
            )
            report.update(
                {
                    "strategy": "selected_edge",
                    "weld_edge_id": edge.edge_id,
                    "weld_edge_length_mm": float(edge.length_mm),
                    "reversed": bool(reverse_weld_edge),
                }
            )
            return frames, report, []

        if operation == "seam_contour":
            samples = self.section_samples(count, 0.5)
            frames, report = self.collision_safe_welding_frames(
                samples,
                clearance_mm,
                standoff_mm,
            )
            report["strategy"] = "surface_contour"
            return frames, report, []

        offset_candidates = (0.5, 0.38, 0.62, 0.26, 0.74, 0.14, 0.86, 0.08, 0.92)
        curve_scales = (1.0, 0.65, 0.35) if operation == "seam_curve" else (1.0,)
        collision_errors: list[str] = []
        for offset_fraction in offset_candidates:
            for curve_scale in curve_scales:
                self.check_cancelled()
                samples = (
                    self.curved_seam(count, offset_fraction, curve_scale)
                    if operation == "seam_curve"
                    else self.linear_seam(count, offset_fraction)
                )
                if len(samples) < 2:
                    continue
                try:
                    frames, report = self.collision_safe_welding_frames(
                        samples,
                        clearance_mm,
                        standoff_mm,
                    )
                except WeldingCollisionError as exc:
                    collision_errors.append(str(exc))
                    continue
                report["strategy"] = operation
                report["seam_offset_fraction"] = float(offset_fraction)
                report["curve_scale"] = float(curve_scale)
                warnings = []
                if abs(offset_fraction - 0.5) > 1e-9:
                    offset_mm = (offset_fraction - 0.5) * float(self.extents[1])
                    warnings.append(
                        f"The projected seam was shifted {abs(offset_mm):.1f} mm "
                        f"toward local {'+Y' if offset_mm > 0.0 else '-Y'} to clear the torch."
                    )
                if operation == "seam_curve" and curve_scale < 1.0:
                    warnings.append(
                        "The projected seam curvature was reduced to maintain torch clearance."
                    )
                return frames, report, warnings

        detail = collision_errors[-1] if collision_errors else "No continuous projected seam was found."
        raise WeldingCollisionError(
            "No collision-free welding seam could be generated on this workpiece. " + detail
        )

    def selected_weld_edge_samples(
        self,
        weld_edge_id: str | None,
        count: int,
        reverse: bool = False,
    ) -> tuple[WeldEdge, list[tuple[np.ndarray, np.ndarray]]]:
        if not weld_edge_id:
            raise ValueError(
                "Select a workpiece edge before computing the selected-edge weld seam."
            )
        edge = next(
            (candidate for candidate in self.asset.weld_edges if candidate.edge_id == weld_edge_id),
            None,
        )
        if edge is None:
            raise ValueError(
                "The selected weld edge is not available on this imported workpiece."
            )
        points, normals = WorkpieceStore.resample_edge_values(
            edge.points_mm,
            edge.normals,
            max(2, int(count)),
        )
        if reverse:
            points = points[::-1]
            normals = normals[::-1]
        return edge, [
            (np.asarray(point, dtype=float), self.normalize(normal))
            for point, normal in zip(points, normals)
        ]

    def linear_seam(
        self,
        count: int,
        offset_fraction: float = 0.5,
    ) -> list[tuple[np.ndarray, np.ndarray]]:
        margin = self.extents[:2] * 0.08
        x = np.linspace(self.minimum[0] + margin[0], self.maximum[0] - margin[0], count)
        y = np.full(count, self.minimum[1] + self.extents[1] * offset_fraction)
        return self.longest_projected_run(np.column_stack((x, y)))

    def curved_seam(
        self,
        count: int,
        offset_fraction: float = 0.5,
        curve_scale: float = 1.0,
    ) -> list[tuple[np.ndarray, np.ndarray]]:
        margin = self.extents[:2] * 0.08
        progress = np.linspace(0.0, 1.0, count)
        x = self.minimum[0] + margin[0] + progress * max(1e-6, self.extents[0] - margin[0] * 2.0)
        center_y = self.minimum[1] + self.extents[1] * offset_fraction
        y = center_y + np.sin(progress * np.pi * 2.0) * self.extents[1] * 0.22 * curve_scale
        return self.longest_projected_run(np.column_stack((x, y)))

    def collision_safe_welding_frames(
        self,
        samples: list[tuple[np.ndarray, np.ndarray]],
        clearance_mm: float,
        standoff_mm: float,
    ) -> tuple[list[np.ndarray], dict]:
        if len(samples) < 2:
            raise WeldingCollisionError("The projected seam contains fewer than two surface points.")

        selected_frames: list[np.ndarray] = []
        previous_x: np.ndarray | None = None
        adjusted_poses = 0
        yaw_angles = np.radians(np.asarray(WELDING_YAW_CANDIDATES_DEG, dtype=float))
        for index, (surface_point, surface_normal) in enumerate(samples):
            self.check_cancelled()
            normal = self.normalize(surface_normal)
            base_frame = self.surface_frame(surface_point + normal * standoff_mm, normal)
            candidates = [self.rotate_frame_about_local_z(base_frame, yaw) for yaw in yaw_angles]
            body_clearances, tcp_clearances = self.welding_frame_clearances(candidates)
            if tcp_clearances[0] < -WELDING_TIP_PENETRATION_TOLERANCE_MM:
                raise WeldingCollisionError(
                    f"Seam point {index + 1}/{len(samples)} places the wire tip "
                    f"{abs(tcp_clearances[0]):.1f} mm inside the workpiece."
                )

            safe_indices = np.flatnonzero(body_clearances >= clearance_mm - 1e-6)
            if not len(safe_indices):
                best_clearance = float(np.max(body_clearances))
                raise WeldingCollisionError(
                    f"At seam point {index + 1}/{len(samples)}, the best torch clearance is "
                    f"{best_clearance:.1f} mm; {clearance_mm:.1f} mm is required."
                )

            if previous_x is None:
                selected_index = int(safe_indices[0])
            else:
                projected_previous = previous_x - normal * float(np.dot(previous_x, normal))
                if float(np.linalg.norm(projected_previous)) < 1e-9:
                    projected_previous = base_frame[:3, 0]
                projected_previous = self.normalize(projected_previous)
                continuity = np.asarray(
                    [float(np.dot(candidates[candidate][:3, 0], projected_previous)) for candidate in safe_indices]
                )
                clearance_bonus = np.minimum(body_clearances[safe_indices] - clearance_mm, 20.0) * 1e-3
                selected_index = int(safe_indices[int(np.argmax(continuity + clearance_bonus))])

            selected = candidates[selected_index]
            selected_frames.append(selected)
            previous_x = selected[:3, 0]
            if abs(float(WELDING_YAW_CANDIDATES_DEG[selected_index])) > 1e-9:
                adjusted_poses += 1

        report = self.validate_welding_frames(
            selected_frames,
            clearance_mm,
            densify=True,
            context="generated welding path",
        )
        report.update(
            {
                "standoff_mm": float(standoff_mm),
                "adjusted_orientation_poses": int(adjusted_poses),
            }
        )
        return selected_frames, report

    def validate_welding_frames(
        self,
        frames: list[np.ndarray],
        clearance_mm: float,
        densify: bool,
        context: str,
    ) -> dict:
        self.check_cancelled()
        if not frames:
            raise WeldingCollisionError("No welding poses were available for collision checking.")
        checked_frames = self.densify_frames(frames) if densify else frames
        self.check_cancelled()
        body_clearances, tcp_clearances = self.welding_frame_clearances(checked_frames)
        self.check_cancelled()
        body_failures = np.flatnonzero(body_clearances < clearance_mm - 1e-6)
        tip_failures = np.flatnonzero(
            tcp_clearances < -WELDING_TIP_PENETRATION_TOLERANCE_MM
        )
        if len(body_failures):
            index = int(body_failures[0])
            raise WeldingCollisionError(
                f"Torch collision detected in the {context} at checked frame "
                f"{index + 1}/{len(checked_frames)}: clearance is "
                f"{body_clearances[index]:.1f} mm; {clearance_mm:.1f} mm is required."
            )
        if len(tip_failures):
            index = int(tip_failures[0])
            raise WeldingCollisionError(
                f"Wire-tip penetration detected in the {context} at checked frame "
                f"{index + 1}/{len(checked_frames)}: the TCP is "
                f"{abs(tcp_clearances[index]):.1f} mm inside the workpiece."
            )
        return {
            "collision_free": True,
            "status": "clear",
            "required_clearance_mm": float(clearance_mm),
            "minimum_tool_clearance_mm": float(np.min(body_clearances)),
            "minimum_tcp_clearance_mm": float(np.min(tcp_clearances)),
            "checked_frames": int(len(checked_frames)),
            "envelope_spheres": int(len(welding_torch_envelope().radii_mm)),
        }

    def welding_frame_clearances(
        self,
        frames: list[np.ndarray],
    ) -> tuple[np.ndarray, np.ndarray]:
        self.check_cancelled()
        envelope = welding_torch_envelope()
        rotations = np.asarray([frame[:3, :3] for frame in frames], dtype=float)
        origins = np.asarray([frame[:3, 3] for frame in frames], dtype=float)
        sphere_centers = (
            np.einsum("fij,sj->fsi", rotations, envelope.centers_tcp_mm)
            + origins[:, np.newaxis, :]
        )
        body_distances = self.surface_distances(sphere_centers.reshape((-1, 3))).reshape(
            (len(frames), -1)
        )
        self.check_cancelled()
        body_clearances = np.min(
            body_distances - envelope.radii_mm[np.newaxis, :],
            axis=1,
        )
        tcp_clearances = self.surface_distances(origins)
        return body_clearances, tcp_clearances

    def surface_distances(self, points: np.ndarray) -> np.ndarray:
        self.check_cancelled()
        if self._implicit_distance is None:
            from vtkmodules.vtkFiltersCore import vtkImplicitPolyDataDistance

            faces = np.column_stack(
                (np.full(len(self.mesh.faces), 3, dtype=int), self.mesh.faces)
            ).ravel()
            self._collision_surface = pv.PolyData(
                np.asarray(self.mesh.vertices, dtype=float),
                faces,
            )
            self._implicit_distance = vtkImplicitPolyDataDistance()
            self._implicit_distance.SetInput(self._collision_surface)
        distances_list: list[float] = []
        for index, point in enumerate(np.asarray(points, dtype=float)):
            if index % 32 == 0:
                self.check_cancelled()
            distances_list.append(float(self._implicit_distance.EvaluateFunction(point)))
        distances = np.asarray(distances_list, dtype=float)
        return distances if self.signed_collision_distance else np.abs(distances)

    def densify_frames(self, frames: list[np.ndarray]) -> list[np.ndarray]:
        from scipy.spatial.transform import Rotation

        if len(frames) < 2:
            return [frame.copy() for frame in frames]
        dense: list[np.ndarray] = []
        angular_step = np.radians(WELDING_SWEEP_ANGULAR_STEP_DEG)
        for start, end in zip(frames[:-1], frames[1:]):
            self.check_cancelled()
            relative_rotvec = Rotation.from_matrix(
                start[:3, :3].T @ end[:3, :3]
            ).as_rotvec()
            linear_distance = float(np.linalg.norm(end[:3, 3] - start[:3, 3]))
            angular_distance = float(np.linalg.norm(relative_rotvec))
            steps = max(
                1,
                int(
                    np.ceil(
                        max(
                            linear_distance / WELDING_SWEEP_LINEAR_STEP_MM,
                            angular_distance / angular_step,
                        )
                    )
                ),
            )
            for step in range(steps):
                if step % 32 == 0:
                    self.check_cancelled()
                blend = step / steps
                frame = np.eye(4)
                frame[:3, :3] = start[:3, :3] @ Rotation.from_rotvec(
                    relative_rotvec * blend
                ).as_matrix()
                frame[:3, 3] = start[:3, 3] * (1.0 - blend) + end[:3, 3] * blend
                dense.append(frame)
        dense.append(frames[-1].copy())
        return dense

    def surface_frame(self, point: np.ndarray, normal: np.ndarray) -> np.ndarray:
        z_axis = self.normalize(normal)
        reference = np.array([1.0, 0.0, 0.0], dtype=float)
        x_axis = reference - z_axis * float(np.dot(reference, z_axis))
        if float(np.linalg.norm(x_axis)) < 1e-9:
            reference = np.array([0.0, 1.0, 0.0], dtype=float)
            x_axis = reference - z_axis * float(np.dot(reference, z_axis))
        x_axis = self.normalize(x_axis)
        y_axis = self.normalize(np.cross(z_axis, x_axis))
        x_axis = self.normalize(np.cross(y_axis, z_axis))
        frame = np.eye(4)
        frame[:3, 0] = x_axis
        frame[:3, 1] = y_axis
        frame[:3, 2] = z_axis
        frame[:3, 3] = point
        return frame

    def rotate_frame_about_local_z(self, frame: np.ndarray, angle: float) -> np.ndarray:
        cosine = float(np.cos(angle))
        sine = float(np.sin(angle))
        rotation = np.array(
            [[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]],
            dtype=float,
        )
        rotated = frame.copy()
        rotated[:3, :3] = frame[:3, :3] @ rotation
        return rotated

    def surface_raster(self, count: int, passes: int) -> list[tuple[np.ndarray, np.ndarray]]:
        passes = max(2, min(passes, count // 2))
        requested_per_pass = max(2, int(np.ceil(count / passes)))

        # Sample cell centers instead of the exact bounding-box edges. Edge rays
        # are numerically fragile and all miss rounded models when only a few
        # rows are requested. Oversampling X also lets circular and concave
        # footprints still return the requested number of usable surface poses.
        candidate_per_pass = max(16, requested_per_pass * 4)
        x_step = self.extents[0] / candidate_per_pass
        y_step = self.extents[1] / passes
        base_x_values = self.minimum[0] + (
            np.arange(candidate_per_pass, dtype=float) + 0.5
        ) * x_step
        y_values = self.minimum[1] + (
            np.arange(passes, dtype=float) + 0.5
        ) * y_step
        xy: list[tuple[float, float]] = []
        for row, y_value in enumerate(y_values):
            self.check_cancelled()
            x_values = base_x_values
            if row % 2:
                x_values = x_values[::-1]
            xy.extend((x_value, y_value) for x_value in x_values)
        samples = self.project_top(np.asarray(xy, dtype=float))

        if len(samples) < count:
            samples = self.denser_surface_raster(samples, count, passes)
        if len(samples) <= count:
            return samples
        indices = np.linspace(0, len(samples) - 1, count, dtype=int)
        return [samples[int(index)] for index in indices]

    def denser_surface_raster(
        self,
        current: list[tuple[np.ndarray, np.ndarray]],
        count: int,
        passes: int,
    ) -> list[tuple[np.ndarray, np.ndarray]]:
        dense_rows = max(16, passes * 4)
        dense_columns = max(16, int(np.ceil(count / dense_rows)) * 8)
        x_step = self.extents[0] / dense_columns
        y_step = self.extents[1] / dense_rows
        base_x_values = self.minimum[0] + (
            np.arange(dense_columns, dtype=float) + 0.5
        ) * x_step
        y_values = self.minimum[1] + (
            np.arange(dense_rows, dtype=float) + 0.5
        ) * y_step
        xy: list[tuple[float, float]] = []
        for row, y_value in enumerate(y_values):
            self.check_cancelled()
            x_values = base_x_values if row % 2 == 0 else base_x_values[::-1]
            xy.extend((x_value, y_value) for x_value in x_values)
        dense_samples = self.project_top(np.asarray(xy, dtype=float))
        if len(dense_samples) > len(current):
            return dense_samples
        return current

    def drilling_cycle(self, grid_size: int, diameter: float) -> list[tuple[np.ndarray, np.ndarray]]:
        grid_size = int(np.clip(grid_size, 2, 6))
        x_values = np.linspace(self.minimum[0] + self.extents[0] * 0.2, self.maximum[0] - self.extents[0] * 0.2, grid_size)
        y_values = np.linspace(self.minimum[1] + self.extents[1] * 0.2, self.maximum[1] - self.extents[1] * 0.2, grid_size)
        projected = self.project_top(np.asarray([(x, y) for y in y_values for x in x_values], dtype=float))
        cycle = []
        depth = max(diameter * 1.5, min(15.0, self.extents[2] * 0.12))
        normal = np.array([0.0, 0.0, 1.0], dtype=float)
        for point, _surface_normal in projected:
            self.check_cancelled()
            cycle.extend(
                [
                    (point + normal * 18.0, normal),
                    (point + normal * 2.0, normal),
                    (point - normal * depth, normal),
                    (point + normal * 18.0, normal),
                ]
            )
        return cycle

    def clearing_path(
        self,
        count: int,
        layers: int,
        tool_diameter: float,
    ) -> list[tuple[np.ndarray, np.ndarray]]:
        base_samples = self.surface_raster(max(count, layers * 8), max(2, min(layers, 12)))
        if not base_samples:
            return []
        stock_top = self.maximum[2] + max(5.0, tool_diameter)
        layer_values = np.linspace(stock_top, self.minimum[2] + self.extents[2] * 0.12, max(2, min(layers, 8)))
        samples = []
        for layer_index, layer in enumerate(layer_values):
            self.check_cancelled()
            row = base_samples if layer_index % 2 == 0 else list(reversed(base_samples))
            for surface_point, _normal in row:
                self.check_cancelled()
                if surface_point[2] < layer - max(0.5, tool_diameter * 0.1):
                    samples.append((np.array([surface_point[0], surface_point[1], layer]), np.array([0.0, 0.0, 1.0])))
                if len(samples) >= count:
                    return samples
        return samples

    def section_samples(self, count: int, height_fraction: float) -> list[tuple[np.ndarray, np.ndarray]]:
        z_value = float(self.minimum[2] + self.extents[2] * height_fraction)
        import trimesh

        segments = trimesh.intersections.mesh_plane(
            self.mesh,
            plane_normal=np.array([0.0, 0.0, 1.0]),
            plane_origin=np.array([0.0, 0.0, z_value]),
        )
        if segments is None or not len(segments):
            return self.surface_raster(count, max(2, int(np.sqrt(count))))
        curve = self.order_segments(np.asarray(segments, dtype=float))
        points = self.resample_polyline(curve, count)
        return self.closest_surface(points)

    def order_segments(self, segments: np.ndarray) -> np.ndarray:
        remaining = [segment.copy() for segment in segments]
        first = remaining.pop(0)
        ordered = [first[0], first[1]]
        tolerance = max(1e-5, float(np.max(self.extents)) * 1e-6)
        while remaining:
            self.check_cancelled()
            current = ordered[-1]
            distances = [
                min(
                    float(np.linalg.norm(segment[0] - current)),
                    float(np.linalg.norm(segment[1] - current)),
                )
                for segment in remaining
            ]
            nearest_index = int(np.argmin(distances))
            if distances[nearest_index] > tolerance * 20.0 and len(ordered) >= 3:
                break
            segment = remaining.pop(nearest_index)
            if float(np.linalg.norm(segment[1] - current)) < float(np.linalg.norm(segment[0] - current)):
                segment = segment[::-1]
            ordered.append(segment[1])
        return np.asarray(ordered, dtype=float)

    def project_top(self, xy_points: np.ndarray) -> list[tuple[np.ndarray, np.ndarray]]:
        return [sample for run in self.project_top_runs(xy_points) for sample in run]

    def longest_projected_run(
        self,
        xy_points: np.ndarray,
    ) -> list[tuple[np.ndarray, np.ndarray]]:
        runs = self.project_top_runs(xy_points)
        return max(runs, key=len) if runs else []

    def project_top_runs(
        self,
        xy_points: np.ndarray,
    ) -> list[list[tuple[np.ndarray, np.ndarray]]]:
        self.check_cancelled()
        if not len(xy_points):
            return []
        ray_height = self.maximum[2] + max(10.0, self.extents[2] * 0.2)
        origins = np.column_stack((xy_points, np.full(len(xy_points), ray_height)))
        directions = np.tile([0.0, 0.0, -1.0], (len(origins), 1))
        locations, ray_indices, triangle_indices = self.mesh.ray.intersects_location(
            origins,
            directions,
            multiple_hits=False,
        )
        self.check_cancelled()
        hits = {}
        for location, ray_index, triangle_index in zip(locations, ray_indices, triangle_indices):
            self.check_cancelled()
            normal = np.asarray(self.mesh.face_normals[int(triangle_index)], dtype=float)
            if normal[2] < 0.0:
                normal = -normal
            hits[int(ray_index)] = (np.asarray(location, dtype=float), self.normalize(normal))
        runs: list[list[tuple[np.ndarray, np.ndarray]]] = []
        previous_index: int | None = None
        for index in sorted(hits):
            self.check_cancelled()
            if previous_index is None or index != previous_index + 1:
                runs.append([])
            runs[-1].append(hits[index])
            previous_index = index
        return runs

    def closest_surface(self, points: np.ndarray) -> list[tuple[np.ndarray, np.ndarray]]:
        import trimesh

        self.check_cancelled()
        closest, _distance, triangle_ids = trimesh.proximity.closest_point(self.mesh, points)
        self.check_cancelled()
        samples = []
        for point, triangle_id in zip(closest, triangle_ids):
            self.check_cancelled()
            normal = np.asarray(self.mesh.face_normals[int(triangle_id)], dtype=float)
            radial = np.asarray(point, dtype=float)
            if float(np.dot(normal, radial)) < 0.0:
                normal = -normal
            samples.append((np.asarray(point, dtype=float), self.normalize(normal)))
        return samples

    def pose_from_surface(self, point: np.ndarray, normal: np.ndarray) -> list[float]:
        return frame_xyzabc(self.surface_frame(point, normal))

    def resample_polyline(self, points: np.ndarray, count: int) -> np.ndarray:
        if len(points) < 2:
            return points
        lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        cumulative = np.concatenate(([0.0], np.cumsum(lengths)))
        if cumulative[-1] < 1e-9:
            return points[:1]
        samples = np.linspace(0.0, cumulative[-1], count)
        return np.column_stack(
            [np.interp(samples, cumulative, points[:, axis]) for axis in range(3)]
        )

    def polyline_length(self, points: np.ndarray) -> float:
        return float(np.sum(np.linalg.norm(np.diff(points, axis=0), axis=1)))

    def normalize(self, vector: np.ndarray) -> np.ndarray:
        length = float(np.linalg.norm(vector))
        if length < 1e-12:
            return np.array([0.0, 0.0, 1.0], dtype=float)
        return np.asarray(vector, dtype=float) / length


class WorkcellRobotModel(robot_sim.RobotModel):
    def __init__(self, urdf_path: Path, home_q_deg, target_q_deg):
        super().__init__(urdf_path, home_q_deg, target_q_deg)
        tool_frame = super().fk_mm(self.home_q, robot_sim.TOOL_LINK)
        tcp_frame = super().tcp_frame_mm(self.home_q)
        self.tool_to_wire_tip_mm = np.linalg.inv(tool_frame) @ tcp_frame
        self.operation_mode = "welding"
        self.tcp_from_flange_mm = self.tcp_from_ik_end_mm.copy()

    def configure_tool(self, mode: str, tcp_xyzabc_from_flange: np.ndarray) -> None:
        if mode not in {"machining", "welding"}:
            raise ValueError("mode must be machining or welding.")
        pose = np.asarray(tcp_xyzabc_from_flange, dtype=float)
        if pose.shape != (6,) or not np.all(np.isfinite(pose)):
            raise ValueError("Flange-to-TCP pose must contain six finite XYZABC values.")
        self.operation_mode = mode
        self.tcp_from_flange_mm = robot_sim.xyzabc_frame_mm(pose)
        self.tcp_from_ik_end_mm = self.tcp_from_flange_mm.copy()

    def flange_frame_mm(self, q: np.ndarray) -> np.ndarray:
        return super().fk_mm(q, robot_sim.FLANGE_LINK)

    def tcp_frame_mm(self, q: np.ndarray) -> np.ndarray:
        if not hasattr(self, "tcp_from_flange_mm"):
            return super().tcp_frame_mm(q)
        return self.flange_frame_mm(q) @ self.tcp_from_flange_mm

    def display_frame_mm(self, q: np.ndarray, link_name: str) -> np.ndarray:
        if link_name == robot_sim.FLANGE_LINK:
            return super().fk_mm(q, robot_sim.TOOL_MOUNT_LINK)
        if link_name == robot_sim.END_EFFECTOR_LINK:
            return self.tcp_frame_mm(q)
        return super().display_frame_mm(q, link_name)

    def visual_frame_mm(self, q: np.ndarray, link_name: str) -> np.ndarray:
        if link_name == robot_sim.TOOL_LINK:
            return self.tcp_frame_mm(q) @ np.linalg.inv(self.tool_to_wire_tip_mm)
        if link_name == "machining_tool":
            return self.tcp_frame_mm(q)
        return super().fk_mm(q, link_name)

    def visual_links(self):
        for link_name, mesh_path, color in super().visual_links():
            if link_name == robot_sim.TOOL_LINK and self.operation_mode != "welding":
                continue
            yield link_name, mesh_path, color

    def generated_visual_meshes(self):
        if self.operation_mode != "machining":
            return []
        cutter = pv.Cylinder(
            center=(0.0, 0.0, 45.0),
            direction=(0.0, 0.0, 1.0),
            radius=8.0,
            height=90.0,
            resolution=32,
        ).triangulate()
        holder = pv.Cylinder(
            center=(0.0, 0.0, 135.0),
            direction=(0.0, 0.0, 1.0),
            radius=24.0,
            height=90.0,
            resolution=32,
        ).triangulate()
        return [("machining_tool", cutter.merge(holder), [0.24, 0.27, 0.29, 1.0])]


@dataclass
class CncToolPath:
    frames: list[np.ndarray]

    @property
    def points(self) -> np.ndarray:
        return np.asarray([frame[:3, 3] for frame in self.frames], dtype=float)

    def target_frames(self, max_count: int = robot_sim.MAX_IK_FRAMES, standoff: float = 0.0) -> list[np.ndarray]:
        return [self.frames[index] for index in self.sample_indices(max_count)]

    def sample_indices(self, max_count: int = robot_sim.MAX_IK_FRAMES) -> list[int]:
        if len(self.frames) <= max_count:
            return list(range(len(self.frames)))
        return [int(index) for index in np.linspace(0, len(self.frames) - 1, max_count)]


class CncRobotSimulation:
    def __init__(self, workpieces: WorkpieceStore) -> None:
        self.workpieces = workpieces
        self.robot_model = WorkcellRobotModel(
            robot_sim.ROBOT_URDF,
            robot_sim.ROBOT_HOME_Q_DEG,
            robot_sim.ROBOT_TARGET_Q_DEG,
        )
        self.solve_lock = threading.Lock()

    def validate_home_joints(self, home_joints: object) -> np.ndarray:
        requested = (
            robot_sim.ROBOT_HOME_Q_DEG
            if home_joints is None
            else home_joints
        )
        try:
            values = np.asarray(requested, dtype=float)
        except (TypeError, ValueError) as exc:
            raise ValueError(
                "homeJoints must contain exactly six finite joint values in degrees."
            ) from exc
        if values.shape != (6,) or not np.all(np.isfinite(values)):
            raise ValueError(
                "homeJoints must contain exactly six finite joint values in degrees."
            )
        limits = np.asarray(self.robot_model.robot.qlim, dtype=float)
        if limits.shape != (2, 6):
            raise ValueError("The robot model does not provide limits for all six joints.")
        values_rad = np.radians(values)
        tolerance = 1e-9
        invalid = np.flatnonzero(
            (values_rad < limits[0] - tolerance)
            | (values_rad > limits[1] + tolerance)
        )
        if len(invalid):
            index = int(invalid[0])
            lower_deg, upper_deg = np.degrees(limits[:, index])
            raise ValueError(
                f"homeJoints J{index + 1} must be between "
                f"{lower_deg:g} and {upper_deg:g} degrees."
            )
        return values.copy()

    def solve(
        self,
        poses: list[list[float]],
        unit_mode: str,
        feed_rate: float = DEFAULT_FEED_MM_MIN,
        stock: dict | None = None,
        mode: str = "machining",
        tcp_pose: list[float] | None = None,
        use_program_orientation: bool = False,
        welding_clearance_mm: float = DEFAULT_WELDING_CLEARANCE_MM,
        home_joints: list[float] | None = None,
        cancellation: ComputeCancellation | None = None,
    ) -> dict:
        if cancellation is not None:
            cancellation.checkpoint()
        if len(poses) < 2:
            raise ValueError("Toolpath must contain at least two XYZABC poses.")
        pose_values = np.asarray(poses, dtype=float)
        if pose_values.ndim != 2 or pose_values.shape[1] != 6 or not np.all(np.isfinite(pose_values)):
            raise ValueError("Every toolpath pose must contain six finite XYZABC values.")
        if len(pose_values) > 2000:
            raise ValueError("Toolpath is limited to 2000 programmed poses.")

        tcp_values = np.asarray(tcp_pose, dtype=float)
        if tcp_values.shape != (6,) or not np.all(np.isfinite(tcp_values)):
            raise ValueError("tcpPose must contain six finite flange-relative XYZABC values.")
        if unit_mode == "imperial":
            tcp_values[:3] *= MM_PER_INCH
        welding_clearance_mm = float(welding_clearance_mm)
        if not np.isfinite(welding_clearance_mm) or not 0.0 <= welding_clearance_mm <= MAX_WELDING_CLEARANCE_MM:
            raise ValueError(
                f"Torch clearance must be between 0 and {MAX_WELDING_CLEARANCE_MM:g} mm."
            )
        home_joints_deg = self.validate_home_joints(home_joints)

        if not self.solve_lock.acquire(blocking=False):
            raise RuntimeError(
                "Another robot computation is still finishing. Wait a moment, then press Compute again."
            )
        try:
            if cancellation is not None:
                cancellation.checkpoint()
            previous_home_joints_deg = self.robot_model.home_q_deg
            try:
                self.robot_model.set_home_joints_deg(home_joints_deg)
                self.robot_model.configure_tool(mode, tcp_values)
                result = self.solve_configured(
                    pose_values,
                    unit_mode,
                    feed_rate,
                    stock,
                    mode,
                    use_program_orientation,
                    welding_clearance_mm,
                    cancellation,
                )
                result["home_joints_deg"] = [
                    float(value) for value in home_joints_deg
                ]
                return result
            finally:
                self.robot_model.set_home_joints_deg(previous_home_joints_deg)
        finally:
            self.solve_lock.release()

    def solve_configured(
        self,
        pose_values: np.ndarray,
        unit_mode: str,
        feed_rate: float,
        stock: dict | None,
        mode: str,
        use_program_orientation: bool,
        welding_clearance_mm: float,
        cancellation: ComputeCancellation | None = None,
    ) -> dict:
        if cancellation is not None:
            cancellation.checkpoint()
        target_frames = [
            pose_to_frame_mm(pose, unit_mode, use_program_orientation)
            for pose in pose_values
        ]
        path = CncToolPath(target_frames)
        sampled_indices = path.sample_indices()
        simulator = self.robot_simulator(path, cancellation)
        if cancellation is not None:
            cancellation.checkpoint()
        q_values = simulator.robot_motion_q
        solved_targets = simulator.target_frames
        collision_report = None
        if mode == "welding":
            collision_report = self.validate_welding_playback(
                simulator,
                stock,
                unit_mode,
                welding_clearance_mm,
                cancellation,
            )
        # Collision failures should be reported before spending most of the
        # request serializing the animated robot scene.
        figure = self.simulator_figure(simulator)
        frames = []
        for index, q in enumerate(q_values):
            if cancellation is not None:
                cancellation.checkpoint()
            frames.append(
                self.robot_frame(
                    q,
                    unit_mode,
                    sampled_indices[index],
                    pose_values[sampled_indices[index]],
                    cancellation,
                )
            )
        playback_frames = self.serialize_playback_frames(
            simulator,
            sampled_indices,
            unit_mode,
            cancellation,
        )
        metrics, warnings = self.simulation_metrics(
            pose_values,
            target_frames,
            solved_targets,
            q_values,
            simulator.playback_q,
            feed_rate,
            unit_mode,
            collision_report,
            cancellation,
        )
        if cancellation is not None:
            cancellation.checkpoint()
        self.add_stock_to_figure(figure, stock, unit_mode, target_frames)
        if cancellation is not None:
            cancellation.checkpoint()
        self.style_figure(figure)
        workpiece_pose = self.workpiece_frame(stock, unit_mode)
        return {
            "ok": True,
            "mode": mode,
            "frames": frames,
            "playback_frames": playback_frames,
            "figure": figure,
            "metrics": metrics,
            "warnings": warnings,
            "collision": collision_report,
            "joint_names": [f"J{index + 1}" for index in range(self.robot_model.robot.n)],
            "link_names": [name for name in ROBOT_LINKS if self.has_link(name)],
            "unit_mode": unit_mode,
            "workpiece_frame": frame_xyzabc(workpiece_pose, unit_mode),
            "tcp_from_flange": frame_xyzabc(self.robot_model.tcp_from_flange_mm, unit_mode),
        }

    def serialize_playback_frames(
        self,
        simulator: robot_sim.RobotHtmlSimulator,
        sampled_indices: list[int],
        unit_mode: str,
        cancellation: ComputeCancellation | None = None,
    ) -> list[dict]:
        frames = []
        for playback_index, (q, target, phase, process_index) in enumerate(
            zip(
                simulator.playback_q,
                simulator.playback_target_frames,
                simulator.playback_phases,
                simulator.playback_process_indices,
            )
        ):
            if cancellation is not None:
                cancellation.checkpoint()
            process_active = process_index is not None
            program_index = (
                sampled_indices[int(process_index)]
                if process_active
                else None
            )
            frame = self.robot_frame(
                q,
                unit_mode,
                program_index,
                np.asarray(frame_xyzabc(target, unit_mode), dtype=float),
                cancellation,
            )
            frame.update(
                {
                    "playback_index": int(playback_index),
                    "process_frame_index": (
                        int(process_index) if process_active else None
                    ),
                    "phase": phase,
                    "process_active": process_active,
                    "process_state": "on" if process_active else "off",
                }
            )
            frames.append(frame)
        if len(frames) != simulator.animation_frames:
            raise RuntimeError("Robot playback readout frames are not aligned.")
        return frames

    def robot_simulator(
        self,
        path: CncToolPath,
        cancellation: ComputeCancellation | None = None,
    ) -> robot_sim.RobotHtmlSimulator:
        return robot_sim.RobotHtmlSimulator(
            self.robot_model,
            HTML_PATH,
            workobject=None,
            surface_path=path,
            animation_frames=WORKSTATION_PLAYBACK_FRAMES,
            cancel_check=(cancellation.checkpoint if cancellation is not None else None),
        )

    def simulator_figure(self, simulator: robot_sim.RobotHtmlSimulator) -> dict:
        return json.loads(pio.to_json(simulator.figure(), validate=False))

    def validate_welding_playback(
        self,
        simulator: robot_sim.RobotHtmlSimulator,
        stock: dict | None,
        unit_mode: str,
        clearance_mm: float,
        cancellation: ComputeCancellation | None = None,
    ) -> dict:
        if cancellation is not None:
            cancellation.checkpoint()
        if not isinstance(stock, dict):
            raise WeldingCollisionError(
                "Welding collision checking requires an imported workpiece or fallback stock."
            )
        asset = self.workpieces.get(stock.get("assetId"))
        if asset is None:
            size = np.asarray(stock.get("size"), dtype=float)
            if size.shape != (3,) or not np.all(np.isfinite(size)) or np.any(size <= 0.0):
                raise ValueError("Stock size must contain three positive finite values.")
            if unit_mode == "imperial":
                size *= MM_PER_INCH
            import trimesh

            box = trimesh.creation.box(extents=size)
            asset = WorkpieceMesh(
                asset_id="fallback-stock",
                filename="Fallback stock",
                vertices_mm=np.asarray(box.vertices, dtype=float),
                faces=np.asarray(box.faces, dtype=int),
                size_mm=size,
            )

        workpiece_frame = self.workpiece_frame(stock, unit_mode)
        workpiece_from_world = np.linalg.inv(workpiece_frame)
        checked_q = self.densify_joint_playback(
            simulator.playback_q,
            cancellation,
        )
        playback_frames = [
            workpiece_from_world @ self.robot_model.tcp_frame_mm(q)
            for q in checked_q
        ]
        if cancellation is not None:
            cancellation.checkpoint()
        planner = CadToolpathPlanner(asset, cancellation)
        report = planner.validate_welding_frames(
            playback_frames,
            clearance_mm,
            densify=False,
            context="actual IK playback",
        )
        report["validation"] = "actual_ik_playback"
        return report

    def densify_joint_playback(
        self,
        q_values: list[np.ndarray],
        cancellation: ComputeCancellation | None = None,
    ) -> list[np.ndarray]:
        """Subdivide executed joint motion before checking the torch sweep.

        The rendered Home transitions intentionally use relatively few frames.
        Collision validation must not assume that those display samples describe
        the complete swept motion, so each joint-space segment is subdivided by
        both joint rotation and actual TCP travel before forward kinematics is
        evaluated by ``validate_welding_playback``.
        """
        if not q_values:
            return []
        if len(q_values) == 1:
            return [np.asarray(q_values[0], dtype=float).copy()]

        dense: list[np.ndarray] = []
        maximum_joint_step = np.radians(WELDING_SWEEP_ANGULAR_STEP_DEG)
        for start_value, end_value in zip(q_values[:-1], q_values[1:]):
            if cancellation is not None:
                cancellation.checkpoint()
            start = np.asarray(start_value, dtype=float)
            end = np.asarray(end_value, dtype=float)
            joint_distance = float(np.max(np.abs(end - start)))
            start_tcp = self.robot_model.tcp_frame_mm(start)
            end_tcp = self.robot_model.tcp_frame_mm(end)
            linear_distance = float(
                np.linalg.norm(end_tcp[:3, 3] - start_tcp[:3, 3])
            )
            steps = max(
                1,
                int(
                    np.ceil(
                        max(
                            joint_distance / maximum_joint_step,
                            linear_distance / WELDING_SWEEP_LINEAR_STEP_MM,
                        )
                    )
                ),
            )
            for step in range(steps):
                if cancellation is not None and step % 32 == 0:
                    cancellation.checkpoint()
                blend = step / steps
                dense.append(start * (1.0 - blend) + end * blend)
        dense.append(np.asarray(q_values[-1], dtype=float).copy())
        return dense

    def robot_frame(
        self,
        q: np.ndarray,
        unit_mode: str,
        program_index: int | None,
        programmed_pose: np.ndarray,
        cancellation: ComputeCancellation | None = None,
    ) -> dict:
        joints = []
        link_names = []
        for link_name in ROBOT_LINKS:
            if cancellation is not None:
                cancellation.checkpoint()
            if not self.has_link(link_name):
                continue
            frame = self.robot_model.display_frame_mm(q, link_name)
            joints.append(convert_point_from_mm(frame[:3, 3], unit_mode))
            link_names.append(link_name)
        tcp_frame = self.robot_model.tcp_frame_mm(q)
        flange_frame = self.robot_model.display_frame_mm(q, robot_sim.FLANGE_LINK)
        return {
            "program_index": int(program_index) if program_index is not None else None,
            "pose": [float(value) for value in programmed_pose],
            "joints": joints,
            "tcp": convert_point_from_mm(tcp_frame[:3, 3], unit_mode),
            "q_deg": [float(value) for value in np.degrees(q)],
            "link_names": link_names,
            "frame_origins": [
                {"name": "WCS / Robot base", "xyzabc": [0.0] * 6},
                {"name": "Robot flange", "xyzabc": frame_xyzabc(flange_frame, unit_mode)},
                {"name": "TCP", "xyzabc": frame_xyzabc(tcp_frame, unit_mode)},
            ],
        }

    def simulation_metrics(
        self,
        pose_values: np.ndarray,
        target_frames: list[np.ndarray],
        solved_targets: list[np.ndarray],
        q_values: list[np.ndarray],
        playback_q_values: list[np.ndarray],
        feed_rate: float,
        unit_mode: str,
        collision_report: dict | None,
        cancellation: ComputeCancellation | None = None,
    ) -> tuple[dict, list[str]]:
        if cancellation is not None:
            cancellation.checkpoint()
        points_mm = np.asarray([frame[:3, 3] for frame in target_frames], dtype=float)
        segment_lengths = np.linalg.norm(np.diff(points_mm, axis=0), axis=1)
        travel_mm = float(np.sum(segment_lengths))
        feed_mm_min = float(feed_rate) * (MM_PER_INCH if unit_mode == "imperial" else 1.0)
        if not np.isfinite(feed_mm_min) or feed_mm_min <= 0.0:
            feed_mm_min = DEFAULT_FEED_MM_MIN
        cycle_time_s = travel_mm / feed_mm_min * 60.0

        playback_q_array = np.asarray(playback_q_values, dtype=float)
        if len(playback_q_array) > 1:
            joint_steps_deg = np.degrees(np.abs(np.diff(playback_q_array, axis=0)))
            max_joint_step_deg = float(np.max(joint_steps_deg))
        else:
            max_joint_step_deg = 0.0

        errors_mm = []
        for q, target in zip(q_values, solved_targets):
            if cancellation is not None:
                cancellation.checkpoint()
            actual = self.robot_model.tcp_frame_mm(q)
            errors_mm.append(float(np.linalg.norm(actual[:3, 3] - target[:3, 3])))
        max_tcp_error_mm = max(errors_mm, default=0.0)

        q_limits = np.asarray(self.robot_model.robot.qlim, dtype=float)
        joint_margin_deg = None
        if q_limits.shape == (2, self.robot_model.robot.n) and len(playback_q_array):
            lower_margin = playback_q_array - q_limits[0]
            upper_margin = q_limits[1] - playback_q_array
            joint_margin_deg = float(np.degrees(np.min(np.minimum(lower_margin, upper_margin))))

        travel_display = travel_mm / MM_PER_INCH if unit_mode == "imperial" else travel_mm
        warnings = []
        if max_tcp_error_mm > 5.0:
            warnings.append(f"Maximum TCP position error is {max_tcp_error_mm:.1f} mm.")
        if max_joint_step_deg > 45.0:
            warnings.append(f"Joint discontinuity detected: {max_joint_step_deg:.1f} deg maximum step.")
        if joint_margin_deg is not None and joint_margin_deg < 2.0:
            warnings.append(f"A robot joint approaches its limit within {joint_margin_deg:.1f} deg.")

        metrics = {
            "program_poses": int(len(pose_values)),
            "ik_poses": int(len(q_values)),
            "animation_frames": int(len(playback_q_values)),
            "travel": travel_display,
            "travel_unit": "in" if unit_mode == "imperial" else "mm",
            "cycle_time_s": cycle_time_s,
            "max_joint_step_deg": max_joint_step_deg,
            "max_tcp_error_mm": max_tcp_error_mm,
            "joint_limit_margin_deg": joint_margin_deg,
            "collision_status": (
                collision_report.get("status") if collision_report else "not_checked"
            ),
            "minimum_tool_clearance_mm": (
                collision_report.get("minimum_tool_clearance_mm")
                if collision_report
                else None
            ),
            "collision_checked_frames": (
                collision_report.get("checked_frames") if collision_report else 0
            ),
            "status": "warning" if warnings else "ready",
        }
        return metrics, warnings

    def add_stock_to_figure(
        self,
        figure: dict,
        stock: dict | None,
        unit_mode: str,
        target_frames: list[np.ndarray],
    ) -> None:
        if isinstance(stock, dict) and stock.get("visible") is False:
            return
        points = np.asarray([frame[:3, 3] for frame in target_frames], dtype=float)
        path_min = np.min(points, axis=0)
        path_max = np.max(points, axis=0)
        default_size = np.maximum(path_max - path_min + np.array([120.0, 120.0, 40.0]), [200.0, 160.0, 40.0])
        default_center = np.array(
            [(path_min[0] + path_max[0]) * 0.5, (path_min[1] + path_max[1]) * 0.5, path_min[2] - default_size[2] * 0.5],
            dtype=float,
        )

        workpiece_frame = self.workpiece_frame(stock, unit_mode, fallback_center=default_center)
        size = np.asarray((stock or {}).get("size", default_size), dtype=float)
        if size.shape != (3,) or not np.all(np.isfinite(size)):
            raise ValueError("Stock size must contain three finite values.")
        if unit_mode == "imperial" and stock:
            size *= MM_PER_INCH
        if np.any(size <= 0.0):
            raise ValueError("Stock dimensions must be greater than zero.")

        asset = self.workpieces.get((stock or {}).get("assetId"))
        if asset is not None:
            vertices = self.transform_points(asset.vertices_mm, workpiece_frame)
            faces = asset.faces
            figure.setdefault("data", []).append(
                {
                    "type": "mesh3d",
                    "x": vertices[:, 0].tolist(),
                    "y": vertices[:, 1].tolist(),
                    "z": vertices[:, 2].tolist(),
                    "i": faces[:, 0].tolist(),
                    "j": faces[:, 1].tolist(),
                    "k": faces[:, 2].tolist(),
                    "color": "#8b949e",
                    "opacity": 0.58,
                    "flatshading": False,
                    "name": f"Workpiece: {asset.filename}",
                    "hovertemplate": f"{asset.filename}<extra></extra>",
                    "showlegend": False,
                }
            )
            self.add_workpiece_origin(figure, workpiece_frame, unit_mode)
            return

        half = size * 0.5
        local_vertices = np.asarray(
            [
                [-half[0], -half[1], -half[2]],
                [half[0], -half[1], -half[2]],
                [half[0], half[1], -half[2]],
                [-half[0], half[1], -half[2]],
                [-half[0], -half[1], half[2]],
                [half[0], -half[1], half[2]],
                [half[0], half[1], half[2]],
                [-half[0], half[1], half[2]],
            ],
            dtype=float,
        )
        vertices = self.transform_points(local_vertices, workpiece_frame)
        figure.setdefault("data", []).append(
            {
                "type": "mesh3d",
                "x": vertices[:, 0].tolist(),
                "y": vertices[:, 1].tolist(),
                "z": vertices[:, 2].tolist(),
                "i": [0, 0, 4, 4, 0, 1, 2, 3, 0, 0, 1, 1],
                "j": [1, 2, 5, 6, 4, 5, 6, 7, 3, 7, 2, 6],
                "k": [2, 3, 6, 7, 5, 6, 7, 4, 7, 4, 6, 5],
                "color": "#8b949e",
                "opacity": 0.34,
                "flatshading": True,
                "name": "Stock",
                "hovertemplate": "Workpiece stock<extra></extra>",
                "showlegend": False,
            }
        )
        edge_indices = ((0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7))
        edge_x, edge_y, edge_z = [], [], []
        for start, end in edge_indices:
            edge_x.extend([vertices[start, 0], vertices[end, 0], None])
            edge_y.extend([vertices[start, 1], vertices[end, 1], None])
            edge_z.extend([vertices[start, 2], vertices[end, 2], None])
        figure["data"].append(
            {
                "type": "scatter3d",
                "mode": "lines",
                "x": edge_x,
                "y": edge_y,
                "z": edge_z,
                "line": {"color": "#56616a", "width": 2},
                "name": "Stock edges",
                "hoverinfo": "skip",
                "showlegend": False,
            }
        )
        self.add_workpiece_origin(figure, workpiece_frame, unit_mode)

    def add_workpiece_origin(self, figure: dict, frame: np.ndarray, unit_mode: str) -> None:
        xyzabc = frame_xyzabc(frame, unit_mode)
        origin = frame[:3, 3]
        figure.setdefault("data", []).append(
            {
                "type": "scatter3d",
                "mode": "markers",
                "x": [float(origin[0])],
                "y": [float(origin[1])],
                "z": [float(origin[2])],
                "marker": {"size": 5, "color": "#111827", "symbol": "diamond"},
                "name": "Workpiece origin",
                "customdata": [[*xyzabc]],
                "hovertemplate": (
                    "Workpiece origin in WCS"
                    "<br>X %{customdata[0]:.3f}  Y %{customdata[1]:.3f}  Z %{customdata[2]:.3f}"
                    "<br>A %{customdata[3]:.3f}  B %{customdata[4]:.3f}  C %{customdata[5]:.3f}"
                    "<extra></extra>"
                ),
                "showlegend": False,
            }
        )

    def workpiece_frame(
        self,
        stock: dict | None,
        unit_mode: str,
        fallback_center: np.ndarray | None = None,
    ) -> np.ndarray:
        fallback = np.zeros(3, dtype=float) if fallback_center is None else np.asarray(fallback_center, dtype=float)
        pose = np.asarray((stock or {}).get("pose", [*fallback, 0.0, 0.0, 0.0]), dtype=float)
        if pose.shape != (6,) or not np.all(np.isfinite(pose)):
            raise ValueError("Workpiece pose must contain six finite XYZABC values.")
        if unit_mode == "imperial" and stock:
            pose[:3] *= MM_PER_INCH
        return robot_sim.xyzabc_frame_mm(pose)

    def transform_points(self, points: np.ndarray, frame: np.ndarray) -> np.ndarray:
        values = np.asarray(points, dtype=float)
        return values @ frame[:3, :3].T + frame[:3, 3]

    def style_figure(self, figure: dict) -> None:
        layout = figure.setdefault("layout", {})
        layout.update(
            {
                "title": None,
                "paper_bgcolor": "#f7f9fa",
                "plot_bgcolor": "#f7f9fa",
                "font": {"family": "Arial, sans-serif", "color": "#263238", "size": 11},
                "margin": {"l": 0, "r": 0, "t": 0, "b": 0},
                "showlegend": False,
                "updatemenus": [],
                "sliders": [],
                "uirevision": "cnc-workcell",
            }
        )
        scene = layout.setdefault("scene", {})
        scene.update(
            {
                "aspectmode": "data",
                "dragmode": "orbit",
                "bgcolor": "#f7f9fa",
                "camera": {"eye": {"x": 1.65, "y": -1.55, "z": 1.05}, "up": {"x": 0, "y": 0, "z": 1}},
            }
        )
        for axis_name in ("xaxis", "yaxis", "zaxis"):
            axis = scene.setdefault(axis_name, {})
            axis.update(
                {
                    "showbackground": True,
                    "backgroundcolor": "#f1f4f5",
                    "gridcolor": "#d8e0e3",
                    "zerolinecolor": "#aab5ba",
                    "showspikes": False,
                }
            )
        figure["config"] = {
            "scrollZoom": True,
            "responsive": True,
            "displaylogo": False,
            "doubleClick": "reset+autosize",
            "modeBarButtonsToRemove": ["toImage", "sendDataToCloud", "hoverClosest3d"],
        }

    def has_link(self, link_name: str) -> bool:
        try:
            self.robot_model.display_frame_mm(self.robot_model.home_q, link_name)
        except (ValueError, TypeError):
            return False
        return True


WORKPIECES = WorkpieceStore()


class Handler(BaseHTTPRequestHandler):
    simulation = CncRobotSimulation(WORKPIECES)

    def log_message(self, _format: str, *args) -> None:
        return

    def do_GET(self) -> None:
        parsed_path = unquote(urlparse(self.path).path)
        if parsed_path == "/health":
            self.send_json(
                200,
                {
                    "ok": True,
                    "robot": "KUKA KR10 R1100 sixx",
                    "tools": {
                        "machining": "Machining cutter",
                        "welding": "Fronius MTB500i welding gun",
                    },
                    "workpiece_formats": sorted(SUPPORTED_WORKPIECE_EXTENSIONS),
                },
            )
            return
        if parsed_path in ("", "/"):
            self.send_file(HTML_PATH, "text/html; charset=utf-8")
            return
        requested = (WEB_DIR / parsed_path.lstrip("/")).resolve()
        if requested.is_file() and (requested == HTML_PATH or WEB_DIR in requested.parents):
            self.send_file(requested)
            return
        self.send_error(404, "File not found")

    def do_POST(self) -> None:
        parsed = urlparse(self.path)
        if parsed.path == "/upload-workpiece":
            self.upload_workpiece(parsed)
            return
        if parsed.path == "/generate-cad-toolpath":
            self.generate_cad_toolpath()
            return
        if parsed.path == "/cancel-compute":
            self.cancel_compute()
            return
        if parsed.path != "/solve-robot-ik":
            self.send_error(404, "Endpoint not found")
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            payload = json.loads(self.rfile.read(length).decode("utf-8"))
            compute_id = validate_compute_id(payload.get("computeId"))
            unit_mode = payload.get("unitMode", "metric")
            if unit_mode not in {"metric", "imperial"}:
                raise ValueError("unitMode must be metric or imperial.")
            poses = payload.get("poses")
            if not isinstance(poses, list):
                raise ValueError("poses must be a list of XYZABC values.")
            feed_rate = float(payload.get("feedRate", DEFAULT_FEED_MM_MIN))
            stock = payload.get("stock")
            mode = payload.get("mode", "machining")
            tcp_pose = payload.get("tcpPose")
            home_joints = payload.get("homeJoints")
            use_program_orientation = bool(payload.get("useProgramOrientation", False))
            welding_clearance = float(
                payload.get("weldingClearanceMm", DEFAULT_WELDING_CLEARANCE_MM)
            )
            with COMPUTATIONS.stage(compute_id, "robot_ik") as cancellation:
                result = self.simulation.solve(
                    poses,
                    unit_mode,
                    feed_rate,
                    stock,
                    mode,
                    tcp_pose,
                    use_program_orientation,
                    welding_clearance,
                    home_joints,
                    cancellation,
                )
            self.send_json(200, result)
        except ComputationCancelled as exc:
            self.send_json(
                409,
                {
                    "ok": False,
                    "cancelled": True,
                    "status": "cancelled",
                    "error": str(exc),
                },
            )
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self.send_json(400, {"ok": False, "error": str(exc)})
        except RuntimeError as exc:
            self.send_json(409, {"ok": False, "error": str(exc)})
        except Exception as exc:
            self.send_json(500, {"ok": False, "error": str(exc)})

    def cancel_compute(self) -> None:
        try:
            length = int(self.headers.get("Content-Length", "0"))
            payload = json.loads(self.rfile.read(length).decode("utf-8"))
            result = COMPUTATIONS.cancel(payload.get("computeId"))
            self.send_json(200, {"ok": True, **result})
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self.send_json(400, {"ok": False, "error": str(exc)})

    def upload_workpiece(self, parsed) -> None:
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if length <= 0 or length > MAX_UPLOAD_BYTES:
                raise ValueError("Upload must contain a workpiece file no larger than 64 MB.")
            filename = parse_qs(parsed.query).get("filename", ["workpiece.step"])[0]
            asset = WORKPIECES.import_file(filename, self.rfile.read(length))
            self.send_json(
                200,
                {
                    "ok": True,
                    "assetId": asset.asset_id,
                    "filename": asset.filename,
                    "sizeMm": [float(value) for value in asset.size_mm],
                    "vertices": int(len(asset.vertices_mm)),
                    "triangles": int(len(asset.faces)),
                    "weldEdges": serialize_weld_edges(asset),
                    "weldEdgeCountTotal": int(asset.weld_edge_count_total),
                    "weldEdgesTruncated": bool(
                        asset.weld_edge_count_total > len(asset.weld_edges)
                    ),
                    "previewFigure": workpiece_preview_figure(asset),
                    "stockSizeMm": [
                        float(value) for value in automatic_stock_size_mm(asset)
                    ],
                    "recommendedTool": recommend_machining_tool(asset, "carving_3d"),
                },
            )
        except Exception as exc:
            self.send_json(400, {"ok": False, "error": str(exc)})

    def generate_cad_toolpath(self) -> None:
        try:
            length = int(self.headers.get("Content-Length", "0"))
            payload = json.loads(self.rfile.read(length).decode("utf-8"))
            compute_id = validate_compute_id(payload.get("computeId"))
            asset = WORKPIECES.get(payload.get("assetId"))
            if asset is None:
                raise ValueError("The imported workpiece is no longer available. Import it again.")
            mode = payload.get("mode", "machining")
            operation = str(payload.get("operation", "carving_3d"))
            point_count = int(payload.get("pointCount", 120))
            passes = int(payload.get("passes", 8))
            tool_diameter = (
                1.0
                if mode == "welding"
                else float(payload.get("toolDiameterMm", 6.0))
            )
            welding_clearance = float(
                payload.get("weldingClearanceMm", DEFAULT_WELDING_CLEARANCE_MM)
            )
            welding_standoff = float(
                payload.get("weldingStandoffMm", DEFAULT_WELDING_STANDOFF_MM)
            )
            weld_edge_id = payload.get("weldEdgeId")
            if weld_edge_id is not None and not isinstance(weld_edge_id, str):
                raise ValueError("weldEdgeId must be a string.")
            reverse_weld_edge = payload.get("reverseWeldEdge", False)
            if not isinstance(reverse_weld_edge, bool):
                raise ValueError("reverseWeldEdge must be true or false.")
            with COMPUTATIONS.stage(compute_id, "cad_toolpath") as cancellation:
                planner = CadToolpathPlanner(asset, cancellation)
                poses, warnings, collision_report = planner.generate(
                    mode,
                    operation,
                    point_count,
                    passes,
                    tool_diameter,
                    welding_clearance,
                    welding_standoff,
                    weld_edge_id,
                    reverse_weld_edge,
                )
                cancellation.checkpoint()
                recommendation = recommend_machining_tool(asset, operation)
            self.send_json(
                200,
                {
                    "ok": True,
                    "poses": poses,
                    "surfaceFollowing": True,
                    "warnings": warnings,
                    "collision": collision_report,
                    "stockSizeMm": [
                        float(value) for value in automatic_stock_size_mm(asset)
                    ],
                    "recommendedTool": recommendation,
                },
            )
        except ComputationCancelled as exc:
            self.send_json(
                409,
                {
                    "ok": False,
                    "cancelled": True,
                    "status": "cancelled",
                    "error": str(exc),
                },
            )
        except Exception as exc:
            self.send_json(400, {"ok": False, "error": str(exc)})

    def send_file(self, path: Path, content_type: str | None = None) -> None:
        data = path.read_bytes()
        mime_type = content_type or mimetypes.guess_type(path.name)[0] or "application/octet-stream"
        self.send_response(200)
        self.send_header("Content-Type", mime_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def send_json(self, status: int, payload: dict) -> None:
        data = json.dumps(payload).encode("utf-8")
        try:
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            # The cancellation endpoint interrupts cooperative work. A client
            # may still close either connection before the response is written.
            return


def main() -> None:
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    url = f"http://{HOST}:{PORT}/"
    print(f"CNC robot simulation server running at: {url}")
    if AUTO_OPEN_BROWSER:
        os.startfile(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("CNC robot simulation server stopped.")


if __name__ == "__main__":
    main()
