# MultiDOFSimulation

Robot path-planning, mesh slicing, and CAD tooling for a Kuka KR10.

## How to run

**First time only:**

```bash
brew install python@3.10 cmake
./setup.sh
```

**Every time after that:**

```bash
python run.py
```

You'll get a menu — pick a number, the script runs. Done.

```
MultiDOFSimulation — pick a script:

  1. Robot 6DOF path planning + animated HTML (main)
     Slicing/Robot6DOFPathplanning.py
     Loads Kuka KR10 URDF + STL, solves IK, writes Robot6DOFPathplanning.html.

  2. Kinematics sandbox (Swift viewer)
  3. CNC toolpath experiment
  4. Mesh visualization (needs pybullet — disabled on macOS)

  q. quit
```

## What each script does

| # | Script | Output |
| --- | --- | --- |
| 1 | [Slicing/Robot6DOFPathplanning.py](Slicing/Robot6DOFPathplanning.py) | `Slicing/Robot6DOFPathplanning.html` — interactive Plotly viewer, auto-opens |
| 2 | [Slicing/rtb_swift_kinematics_sandbox.py](Slicing/rtb_swift_kinematics_sandbox.py) | Browser Swift window (roboticstoolbox) |
| 3 | [Slicing/CNCtoolpath.py](Slicing/CNCtoolpath.py) | Toolpath over an STL |
| 4 | [Slicing/meshvisual.py](Slicing/meshvisual.py) | PyBullet window — see [PyBullet note](#pybullet-on-macos) |

## What `setup.sh` does

1. Creates `.venv/` with Python 3.10.
2. Installs `requirements.txt` + `xacro`.
3. `git submodule update --init` — fetches the ROS-Industrial `kuka_experimental` package into [Slicing/robot_models/](Slicing/robot_models/).
4. Resolves ROS `$(find pkg)` references in the `.xacro` files to absolute paths.
5. Compiles `kr10r1100sixx.xacro` → `kr10r1100sixx_pybullet.urdf`.
6. Rewrites `package://` mesh URIs to absolute paths so roboticstoolbox/pyvista can load them.

Safe to re-run; skips the URDF step if it already exists.

## PyBullet on macOS

`pybullet` is commented out in `requirements.txt` because its bundled zlib clashes with the modern Xcode SDK and pip can't build it on Apple Silicon. Only [Slicing/meshvisual.py](Slicing/meshvisual.py) uses it — everything else works without it. Use conda or a Linux/Windows machine if you need it.

## Layout

```
MultiDOFSimulation/
├── run.py                  # interactive launcher (this is the starting point)
├── setup.sh                # one-shot setup
├── requirements.txt
├── Slicing/
│   ├── Robot6DOFPathplanning.py   # option 1 — main
│   ├── rtb_swift_kinematics_sandbox.py
│   ├── CNCtoolpath.py
│   ├── meshvisual.py              # needs pybullet
│   ├── Ramp.stl, *.stl, *.obj     # work-object meshes
│   ├── robot_models/kuka_experimental/  # git submodule
│   └── StepRobotFrames/           # CAD-to-robot-frame tools
└── .venv/                  # created by setup.sh (git-ignored)
```

## Pin notes

- `numpy<2` — `spatialgeometry` was built against the numpy 1.x C ABI.
- `cadquery==2.4.0` — matches `cadquery-ocp` 7.7.x wheels for Python 3.10 arm64.
- Python 3.10 — newer versions may not resolve `roboticstoolbox-python`/`spatialgeometry`/`cadquery-ocp` wheels.
