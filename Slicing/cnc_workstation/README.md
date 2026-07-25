# CNC Robot Workstation

This folder contains the browser machining/welding process calculator,
toolpath editor, and KUKA KR10 simulation application.

## Structure

```text
cnc_workstation/
|-- server.py
|-- web/
|   |-- index.html
|   |-- app.css
|   `-- app.js
`-- tests/
    `-- browser_smoke.mjs
```

The server imports shared robot kinematics from
`Slicing/robot_path_planner/Robot6DOFPathplanning.py` and serves only files
inside `web/`.

## Run

From the repository root:

```powershell
.\.venv\Scripts\python.exe Slicing\cnc_workstation\server.py
```

Open `http://127.0.0.1:8770/`.

Set `CNC_AUTO_OPEN_BROWSER=0` to prevent the server from opening a browser tab.

## Operation Modes

- **Machining** shows feeds, speeds, MRR, machining paths, and a cutter model.
- **Welding** shows wire, voltage, current, shielding gas, heat input,
  deposition rate, welding paths, and the Fronius MTB500i torch.

The operation dropdown changes the relevant process controls, tool model,
default flange-to-TCP transform, workcell labels, cycle data, and export name.

## Workpiece Import

Use **Workpiece Setup** to import `.step`, `.stp`, or `.stl` geometry. STEP
files are tessellated locally with CadQuery/OpenCascade. The uploaded model is
centered at its bounding-box center and stored only for the current server
session.

`Workpiece XYZABC in WCS` places that model relative to robot-base WCS.
Program start/end poses are workpiece-local and are transformed through this
frame before IK. If no CAD model is imported, the fallback stock box uses the
same workpiece frame.

## Tool And Frame Convention

`TCP XYZABC relative to robot flange` is a true flange-to-TCP transform used
by IK and visualization. Machining and Welding have independent defaults.
Moving this frame relocates the displayed cutter or Fronius torch so its tip
matches the configured TCP.

Generated targets keep TCP X radially away from the robot base and TCP Z
upward. The welding nozzle leans 60 degrees toward TCP +X from the upward
surface normal.

Axis endpoint dots are omitted. Each coordinate frame has one origin marker,
and the **Frame Origins** tab records WCS, workpiece, flange, and TCP XYZABC
relative to robot-base WCS.

Uploads are limited to 64 MB and 120,000 tessellated triangles.

## Geometry-Driven Operations

When a CAD workpiece is loaded, Compute replaces the generic parametric path
with a path calculated from the imported surface:

- **Machining:** 3D surface carving, surface milling, layered stock clearing,
  contour milling, and drilling cycles.
- **Welding:** projected line seams, projected curved seams, and
  surface-contour seams.

For 3D carving, a ball-nose cutter follows a top-projected height map while
remaining aligned with workpiece +Z. This is suitable for three-axis-accessible
statue and relief geometry. Undercuts require another indexed workpiece setup.
Clearing is currently a geometric roughing preview and must be collision
checked before execution.

With automatic stock enabled, the raw stock block is calculated from the
target model bounds plus machining allowance. The target STL remains visible
inside the translucent stock. Automatic tool selection chooses a twist drill,
flat end mill, or ball-nose cutter and estimates diameter and flute count from
the model size and selected operation.

The displayed **Robot flange** frame uses the operational `tool0` convention
instead of the URDF link convention. This makes flange Z point from the flange
toward the process/tool side; for the default machining setup it is normal to
the table and points downward. IK still uses the untouched physical URDF
flange transform.

## Browser Test

With the server running:

```powershell
node Slicing\cnc_workstation\tests\browser_smoke.mjs
```
