# Robot Path Planner

This package contains the KR10 surface path planner and its browser interaction
script.

Run it from the repository root:

```powershell
.\.venv\Scripts\python.exe Slicing\robot_path_planner\Robot6DOFPathplanning.py
```

The planner reads workpiece geometry from `../assets/workpieces/`, loads the
robot from `../robot_models/`, and writes the interactive viewer to
`../outputs/Robot6DOFPathplanning.html`.
