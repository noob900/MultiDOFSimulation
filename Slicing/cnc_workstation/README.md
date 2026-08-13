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
|   |-- app.js
|   |-- cad_viewer.js
|   `-- vendor/three*.js
`-- tests/
    |-- browser_smoke.mjs
    |-- cad_viewer_audit.mjs
    `-- interaction_audit.mjs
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
files are tessellated locally with the OpenCascade bindings. The uploaded model is
centered at its bounding-box center and stored only for the current server
session. Import stops at a geometry preview so you can verify placement and,
for welding, choose the seam before starting IK with **Compute**.

In **Welding** mode, imported parts also expose selectable weld edges. STEP
imports use the model's original CAD edges, including sampled lines, arcs, and
curves. STL has no CAD topology, so the importer exposes only open boundaries
and sharp mesh creases instead of every triangle edge. Choose **Existing CAD
Edge / Curve**, click **Zoom & Pick Edge** above the 3D view, and then click a
bright cyan edge on the focused part. The selected edge turns orange, remains
attached to the workpiece placement frame, and can be reversed before Compute.
The **Edge list** in Workpiece Setup provides a keyboard-accessible fallback.

To keep the 3D picker responsive, the viewer displays at most 750 detected
edges and reports the full detected count when a model exceeds that limit. If
the required seam is not in that displayed set, simplify or split the CAD part
before import.

The selected edge defines a single-part seam reference. A true butt, lap, or
fillet joint between two independently positioned parts will require a future
multi-part/edge-pair workflow. Always verify torch side, joint preparation,
clearance, and the generated robot motion before using a program on equipment.

`Workpiece XYZABC in WCS` places that model relative to robot-base WCS.
Program start/end poses are workpiece-local and are transformed through this
frame before IK. If no CAD model is imported, the fallback stock box uses the
same workpiece frame.

Workpiece and TCP XYZABC fields preview placement immediately, but they never
start path generation or IK. Any changed input marks the previous result stale;
press **Compute** once when the complete setup is ready. That single action
performs one path-generation stage and one IK stage. While a calculation is
active, the Compute and playback Stop buttons become **Stop Compute**, and the
status line reports the current stage and elapsed time. Stop signals both the
browser and Python worker, and CAD-path and IK requests also have bounded
deadlines.

## Robot Home Position

**Robot Home Position** defines the KUKA start and return posture directly as
six joint angles, J1 through J6, in degrees. The default is
`[0, -90, 90, 0, 0, 0]`. Each value is checked against the corresponding robot
joint limit before path generation begins. Joint angles are independent of the
Metric/Imperial length setting, and a custom Home posture is retained when the
display units change.

Editing Home only marks the previous solution stale; it does not start path
generation or IK. On the next explicit **Compute**, the selected Home posture
is sent with the IK request and used as both ends of the complete motion:

```text
Home -> approach -> machining/welding path -> return -> Home
```

The timeline and Current Joints tab show the complete motion, including the
Home and approach/return frames. The Robot Program table remains focused on
the machining or welding process targets, so approach and return motion cannot
be mistaken for active cutting or welding. **Stop** returns playback to the
first Home frame.

CSV export contains explicit `HOME START` and `HOME END` moves around the
process targets. Project JSON stores `home_joints_deg`, the process-only solved
frames, the executable Home/process/Home frames, and the dense playback frames.

## CAD Placement Viewport

The workcell is rendered with a local Three.js CAD viewport instead of the
Plotly animation surface. It supports mouse-wheel zoom, orbit, pan, fitted
ISO/front/top cameras, mesh picking, and direct frame placement.

Choose **Workpiece** or **TCP / Tool** in the Placement toolbar. **Move** shows
XYZ translation arrows and **Rotate** shows rotation rings. Transform space can
be World or Local, with optional fine/normal/coarse snapping. Clicking the
workpiece or tool also selects it. During a drag, the mesh, toolpath, frame,
and matching XYZABC fields move immediately. Releasing the handle commits the
pose and marks the previous solution stale. Press **Compute** to regenerate the
path, IK, tool placement, and welding collision clearance from that placement.

The Three.js runtime and controls are pinned in `web/vendor`, so the viewport
does not require a CDN or internet connection while the local server runs.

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
  surface-contour seams, plus a user-selected STEP/STL feature edge.

### Welding Collision Guard

Welding paths are checked against the imported CAD mesh with a conservative
multi-sphere envelope fitted to the actual Fronius MTB500i visual geometry.
Only the final 2 mm wire-contact region is excluded from the torch-body
envelope. `Torch Clearance` sets the required body-to-workpiece gap and `TCP
Standoff` sets the wire-tip distance along the selected surface normal.

For projected line and curve seams, the planner tests continuous torch
azimuths and nearby surface strips. It keeps the nearest collision-free seam
and reports any automatic shift in Messages. Motion between programmed poses
is swept at 5 mm / 5 degree intervals. After IK, all joint-interpolated
playback frames are checked again against the workpiece. Compute fails instead
of displaying the motion when the torch body collides or the TCP penetrates the
model. The minimum verified torch clearance is shown below the workcell.

This guard currently covers the welding torch and workpiece. Full-cell checks
for robot links, fixtures, self-collision, cables, and external axes still need
to be completed before a program can be considered production-ready.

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
node Slicing\cnc_workstation\tests\cad_viewer_audit.mjs
node Slicing\cnc_workstation\tests\interaction_audit.mjs
.\.venv\Scripts\python.exe -m unittest discover -s Slicing\cnc_workstation\tests -p "test_*.py" -v
```

The smoke test covers machining, real STL import, collision-checked welding,
and mobile layout. The CAD audit checks nonblank robot pixels, wheel zoom,
placement gizmo settings, workpiece/TCP commits that stay stale until an
explicit Compute, and animated robot mesh movement. The interaction audit
clicks calculators, unit and mode controls, camera views, playback controls,
tabs, visibility toggles,
Reset, and both export buttons while checking browser exceptions and failed
network requests. The Python tests exercise every CAD machining and welding
strategy.
