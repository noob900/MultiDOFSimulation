# MultiDOFSimulation

Python tools for mesh slicing, surface toolpath generation, and multi-DOF robot path visualization.

The current main workflow is in `Slicing/robot_path_planner/Robot6DOFPathplanning.py`. It loads a workobject STL, lets you select a surface in a PyVista window, generates a surface-following path, solves KR10 robot poses with Robotics Toolbox, and writes an interactive Plotly HTML simulation.

## Project Layout

```text
MultiDOFSimulation/
|-- requirements.txt
|-- Slicing/
|   |-- assets/
|   |   |-- workpieces/
|   |   `-- legacy_tools/
|   |-- cnc_workstation/
|   |   |-- server.py
|   |   |-- web/
|   |   `-- tests/
|   |-- experiments/
|   |   |-- meshvisual.py
|   |   |-- CNCtoolpath.py
|   |   `-- rtb_swift_kinematics_sandbox.py
|   |-- robot_path_planner/
|   |   |-- Robot6DOFPathplanning.py
|   |   `-- Robot6DOFPathplanning_click_readout.js
|   |-- outputs/
|   |-- robot_models/
|   `-- StepRobotFrames/
|       |-- step_to_robot_frames.py
|       |-- cad_processor.py
|       |-- robot_cam_simulator.py
|       `-- visualize_toolpath.py
`-- .gitignore
```

## Setup

Use Python 3.12 on Windows.

```powershell
git clone https://github.com/noob900/MultiDOFSimulation.git
cd MultiDOFSimulation
python -m venv .venv
.\.venv\Scripts\activate
python -m pip install -r requirements.txt
```

The dependency versions intentionally pin a few packages:

- `numpy<2` keeps compiled robotics packages compatible.
- `vtk==9.3.1` avoids a Windows DLL load issue seen with newer VTK wheels.
- `cadquery==2.4.0` works with the NumPy 1.x robotics stack.

## Verify Installation

```powershell
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe -c "import numpy, scipy, trimesh, pyvista, plotly, pybullet, roboticstoolbox, spatialmath; print('Environment ready')"
```

## Run The 6-DOF Robot Path Planner

```powershell
.\.venv\Scripts\python.exe Slicing\robot_path_planner\Robot6DOFPathplanning.py
```

Workflow:

1. The script loads `Slicing/assets/workpieces/Ramp.stl`.
2. A PyVista window opens.
3. Click one face on the STL surface.
4. Press `d`, press `Enter`, or click the Done checkbox.
5. The script generates robot path frames and writes `Slicing/outputs/Robot6DOFPathplanning.html`.
6. The HTML viewer opens with the animated KR10 robot path.

## Run The CNC Robot Workstation

```powershell
.\.venv\Scripts\python.exe Slicing\cnc_workstation\server.py
```

Open `http://127.0.0.1:8770/`. The workstation combines mode-specific
machining and welding data, live STEP/STP/STL workpiece import, editable
workpiece and flange-to-TCP XYZABC frames, six-axis toolpaths, KR10 inverse
kinematics, geometry-driven welding seams, CNC drilling/milling/contouring/
clearing/3D-carving strategies, automatic stock sizing and tool selection,
and robot playback.

## Main Files

| File | Purpose |
| --- | --- |
| `Slicing/robot_path_planner/Robot6DOFPathplanning.py` | Main KR10 6-DOF surface path planner and HTML robot simulator |
| `Slicing/cnc_workstation/server.py` | Local CNC workstation and robot IK server |
| `Slicing/cnc_workstation/web/` | Workstation HTML, CSS, and JavaScript |
| `Slicing/cnc_workstation/tests/browser_smoke.mjs` | End-to-end browser smoke test |
| `Slicing/experiments/meshvisual.py` | Mesh slicing and PyVista visualization experiments |
| `Slicing/experiments/CNCtoolpath.py` | CNC/toolpath generation experiments |
| `Slicing/experiments/rtb_swift_kinematics_sandbox.py` | Robotics Toolbox and Swift IK sandbox |
| `Slicing/StepRobotFrames/step_to_robot_frames.py` | STEP/CAD surface frame generator |
| `Slicing/StepRobotFrames/cad_processor.py` | CAD processing helper |

## Robot Model

The KR10 model is stored under:

```text
Slicing/robot_models/kuka_experimental/kuka_kr10_support/
```

The script expects this URDF:

```text
Slicing/robot_models/kuka_experimental/kuka_kr10_support/urdf/kr10r1100sixx_welding_torch.urdf
```

The model assets are based on the ROS-Industrial KUKA experimental support package.

## Troubleshooting

### `ImportError: DLL load failed while importing vtkRenderingMatplotlib`

Install the pinned VTK version:

```powershell
.\.venv\Scripts\python.exe -m pip install "vtk==9.3.1"
```

### NumPy 2.x compatibility errors

The robotics stack currently needs NumPy 1.x:

```powershell
.\.venv\Scripts\python.exe -m pip install "numpy<2"
```

### Missing URDF

Make sure this file exists:

```text
Slicing/robot_models/kuka_experimental/kuka_kr10_support/urdf/kr10r1100sixx_welding_torch.urdf
```

### Viewer Is Slow

Reduce these constants in `Slicing/robot_path_planner/Robot6DOFPathplanning.py`:

- `MESH_REDUCTION`
- `MAX_IK_FRAMES`
- `PATH_FRAME_DISPLAY_STEP`

## Notes

- Generated local environments belong in `.venv/` and are ignored by Git.
- Python caches and generated temporary outputs should not be committed.
- Generated simulations are written under `Slicing/outputs/`, which is ignored by Git.

## Status

Active development.
