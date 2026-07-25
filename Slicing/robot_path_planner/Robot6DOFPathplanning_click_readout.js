const plot = document.getElementById('{plot_id}');
const readout = document.createElement('div');
readout.style.position = 'fixed';
readout.style.left = '12px';
readout.style.bottom = '12px';
readout.style.zIndex = '9999';
readout.style.padding = '10px 12px';
readout.style.background = 'rgba(255,255,255,0.92)';
readout.style.border = '1px solid #999';
readout.style.font = '13px Arial, sans-serif';
readout.style.color = '#111';
readout.innerHTML = 'Click a path point or frame axis to inspect XYZ ABC in WCS.';
document.body.appendChild(readout);

const livePanel = document.createElement('div');
livePanel.style.position = 'fixed';
livePanel.style.right = '12px';
livePanel.style.top = '58px';
livePanel.style.zIndex = '9999';
livePanel.style.width = '246px';
livePanel.style.padding = '10px';
livePanel.style.background = 'rgba(255,255,255,0.94)';
livePanel.style.border = '1px solid #999';
livePanel.style.font = '12px Arial, sans-serif';
livePanel.style.color = '#111';
livePanel.innerHTML = `
    <div style="font-weight:700; margin-bottom:8px;">Workpiece XYZABC</div>
    <div id="livePoseGrid" style="display:grid; grid-template-columns: 24px 1fr; gap:6px 8px; align-items:center;"></div>
            <div style="display:flex; gap:6px; margin-top:8px;">
                <button id="liveCompute" type="button" style="flex:1;">Compute</button>
                <button id="liveReset" type="button" style="flex:1;">Reset</button>
            </div>
            <div style="display:flex; gap:6px; margin-top:6px;">
                <button id="drawPathToggle" type="button" style="flex:1;">Draw Path</button>
                <button id="drawPathUndo" type="button" style="flex:1;">Undo</button>
                <button id="drawPathClear" type="button" style="flex:1;">Clear</button>
            </div>
            <div id="livePoseStatus" style="margin-top:7px; color:#333;">Edit XYZABC, then press Compute.</div>
        `;
document.body.appendChild(livePanel);

const initialPose = {
    x: $workobject_x,
    y: $workobject_y,
    z: $workobject_z,
    a: $workobject_a,
    b: $workobject_b,
    c: $workobject_c
};
const livePose = {...initialPose};
const poseFields = [
    ['x', 'X', 'mm', 10],
    ['y', 'Y', 'mm', 10],
    ['z', 'Z', 'mm', 10],
    ['a', 'A', 'deg', 5],
    ['b', 'B', 'deg', 5],
    ['c', 'C', 'deg', 5],
];
const poseInputs = {};
const poseGrid = livePanel.querySelector('#livePoseGrid');
const poseStatus = livePanel.querySelector('#livePoseStatus');
let drawPathEnabled = false;
let drawnPathPoints = [];
let drawnPathTraceIndex = null;
poseFields.forEach(function(field) {
    const [key, label, unit, step] = field;
    const labelEl = document.createElement('label');
    labelEl.textContent = label;
    labelEl.setAttribute('for', 'livePose-' + key);
    const number = document.createElement('input');
    number.id = 'livePose-' + key;
    number.type = 'number';
    number.step = String(step);
    number.value = String(livePose[key]);
    number.title = unit;
    number.style.width = '100%';
    number.style.boxSizing = 'border-box';
    poseInputs[key] = number;
    poseGrid.appendChild(labelEl);
    poseGrid.appendChild(number);
    number.addEventListener('keydown', function(event) {
        if (event.key === 'Enter') {
            computeLiveWorkpiece();
        }
    });
});

livePanel.querySelector('#liveCompute').addEventListener('click', computeLiveWorkpiece);
livePanel.querySelector('#liveReset').addEventListener('click', function() {
    Object.keys(initialPose).forEach(function(key) {
        livePose[key] = initialPose[key];
        poseInputs[key].value = String(initialPose[key]);
    });
    computePythonSimulation();
});
livePanel.querySelector('#drawPathToggle').addEventListener('click', function() {
    drawPathEnabled = !drawPathEnabled;
    this.textContent = drawPathEnabled ? 'Drawing On' : 'Draw Path';
    this.style.background = drawPathEnabled ? '#cde8ff' : '';
    poseStatus.textContent = drawPathEnabled
        ? 'Click points on the STL surface, then press Compute.'
        : 'Drawing paused.';
});
livePanel.querySelector('#drawPathUndo').addEventListener('click', function() {
    drawnPathPoints.pop();
    updateDrawnPathTrace();
});
livePanel.querySelector('#drawPathClear').addEventListener('click', function() {
    clearDrawnPath();
});

function computeLiveWorkpiece() {
    for (const key of Object.keys(poseInputs)) {
        const value = Number(poseInputs[key].value);
        if (!Number.isFinite(value)) {
            poseStatus.textContent = 'Invalid value for ' + key.toUpperCase() + '.';
            return;
        }
        livePose[key] = value;
    }
    computePythonSimulation();
}

async function computePythonSimulation() {
    if (window.location.protocol === 'file:') {
        updateLiveWorkpiece();
        poseStatus.textContent = 'Opened as a file, so only the browser traces moved. Run the Python script for full path and IK recompute.';
        return;
    }
    poseStatus.textContent = 'Computing path and robot simulation in Python...';
    try {
                const response = await fetch('/compute', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({
                        xyzabc: [livePose.x, livePose.y, livePose.z, livePose.a, livePose.b, livePose.c],
                        drawn_path: drawnPathPoints.length >= 2 ? drawnPathPoints : null
                    })
                });
        const payload = await response.json();
        if (!response.ok || !payload.ok) {
            throw new Error(payload.error || 'Python recompute failed.');
        }
        await Plotly.react(plot, payload.figure.data, payload.figure.layout, payload.figure.config || {});
        if (payload.figure.frames) {
            Plotly.addFrames(plot, payload.figure.frames);
        }
                refreshLiveTraceBases();
                drawnPathTraceIndex = null;
                if (drawnPathPoints.length >= 2) {
                    clearDrawnPath();
                }
                poseStatus.textContent =
                    'Computed ' + payload.path_source + ' path: ' + payload.path_frames + ' path frames and ' +
                    payload.animation_frames + ' animation frames.';
            } catch (error) {
                poseStatus.textContent = 'Compute failed: ' + error.message;
            }
        }

function clickPointXYZ(point) {
    const xyz = [Number(point.x), Number(point.y), Number(point.z)];
    if (xyz.every(Number.isFinite)) {
        return xyz;
    }
    const row = point.customdata;
    if (row && row.length >= 4) {
        const customXYZ = [Number(row[1]), Number(row[2]), Number(row[3])];
        if (customXYZ.every(Number.isFinite)) {
            return customXYZ;
        }
    }
    return null;
}

function updateDrawnPathTrace() {
    if (drawnPathPoints.length === 0) {
        if (drawnPathTraceIndex !== null) {
            Plotly.deleteTraces(plot, [drawnPathTraceIndex]);
            drawnPathTraceIndex = null;
        }
        poseStatus.textContent = 'Drawn path cleared.';
        return;
    }
    const trace = {
        type: 'scatter3d',
        mode: 'lines+markers',
        x: drawnPathPoints.map(function(point) { return point[0]; }),
        y: drawnPathPoints.map(function(point) { return point[1]; }),
        z: drawnPathPoints.map(function(point) { return point[2]; }),
        line: {color: 'magenta', width: 7},
        marker: {color: 'magenta', size: 5},
        name: 'Drawn robot path',
        hoverinfo: 'name'
    };
    if (drawnPathTraceIndex === null) {
        Plotly.addTraces(plot, [trace]).then(function() {
            drawnPathTraceIndex = plot.data.length - 1;
        });
    } else {
        Plotly.restyle(plot, {x: [trace.x], y: [trace.y], z: [trace.z]}, [drawnPathTraceIndex]);
    }
    poseStatus.textContent = 'Drawn path points: ' + drawnPathPoints.length + '. Press Compute to run robot path.';
}

function clearDrawnPath() {
    drawnPathPoints = [];
    updateDrawnPathTrace();
}

function isLiveWorkpieceTrace(trace) {
    const name = trace.name || '';
    return name === 'Workobject' ||
        name === 'Selected surface' ||
        name === 'Surface path' ||
        name === 'Current path point' ||
        name.startsWith('Workobject ') ||
        name.startsWith('Path frame ');
}

const liveTraceIndices = [];
function refreshLiveTraceBases() {
    liveTraceIndices.length = 0;
    plot.data.forEach(function(trace, index) {
        if (!isLiveWorkpieceTrace(trace) || !trace.x || !trace.y || !trace.z) {
            return;
        }
        trace._baseX = Array.from(trace.x);
        trace._baseY = Array.from(trace.y);
        trace._baseZ = Array.from(trace.z);
        liveTraceIndices.push(index);
    });
}
refreshLiveTraceBases();

function degToRad(value) {
    return value * Math.PI / 180.0;
}

function poseMatrix(pose) {
    const a = degToRad(pose.a);
    const b = degToRad(pose.b);
    const c = degToRad(pose.c);
    const ca = Math.cos(a), sa = Math.sin(a);
    const cb = Math.cos(b), sb = Math.sin(b);
    const cc = Math.cos(c), sc = Math.sin(c);
    return [
        [ca * cb, ca * sb * sc - sa * cc, ca * sb * cc + sa * sc, pose.x],
        [sa * cb, sa * sb * sc + ca * cc, sa * sb * cc - ca * sc, pose.y],
        [-sb, cb * sc, cb * cc, pose.z],
        [0, 0, 0, 1]
    ];
}

function inverseRigid(matrix) {
    const inv = [
        [matrix[0][0], matrix[1][0], matrix[2][0], 0],
        [matrix[0][1], matrix[1][1], matrix[2][1], 0],
        [matrix[0][2], matrix[1][2], matrix[2][2], 0],
        [0, 0, 0, 1]
    ];
    inv[0][3] = -(inv[0][0] * matrix[0][3] + inv[0][1] * matrix[1][3] + inv[0][2] * matrix[2][3]);
    inv[1][3] = -(inv[1][0] * matrix[0][3] + inv[1][1] * matrix[1][3] + inv[1][2] * matrix[2][3]);
    inv[2][3] = -(inv[2][0] * matrix[0][3] + inv[2][1] * matrix[1][3] + inv[2][2] * matrix[2][3]);
    return inv;
}

function multiply4(left, right) {
    const out = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
    for (let row = 0; row < 4; row++) {
        for (let col = 0; col < 4; col++) {
            for (let k = 0; k < 4; k++) {
                out[row][col] += left[row][k] * right[k][col];
            }
        }
    }
    return out;
}

function transformPoint(matrix, x, y, z) {
    return [
        matrix[0][0] * x + matrix[0][1] * y + matrix[0][2] * z + matrix[0][3],
        matrix[1][0] * x + matrix[1][1] * y + matrix[1][2] * z + matrix[1][3],
        matrix[2][0] * x + matrix[2][1] * y + matrix[2][2] * z + matrix[2][3]
    ];
}

const inverseInitialPoseMatrix = inverseRigid(poseMatrix(initialPose));

function updateLiveWorkpiece() {
    const delta = multiply4(poseMatrix(livePose), inverseInitialPoseMatrix);
    const update = {x: [], y: [], z: []};
    liveTraceIndices.forEach(function(traceIndex) {
        const trace = plot.data[traceIndex];
        const nextX = [];
        const nextY = [];
        const nextZ = [];
        for (let pointIndex = 0; pointIndex < trace._baseX.length; pointIndex++) {
            const point = transformPoint(
                delta,
                Number(trace._baseX[pointIndex]),
                Number(trace._baseY[pointIndex]),
                Number(trace._baseZ[pointIndex])
            );
            nextX.push(point[0]);
            nextY.push(point[1]);
            nextZ.push(point[2]);
        }
        update.x.push(nextX);
        update.y.push(nextY);
        update.z.push(nextZ);
    });
    Plotly.restyle(plot, update, liveTraceIndices);
}

plot.on('plotly_click', function(data) {
    const point = data.points[0];
    if (drawPathEnabled) {
        const xyz = clickPointXYZ(point);
        if (!xyz) {
            poseStatus.textContent = 'Could not read XYZ from that click.';
            return;
        }
        drawnPathPoints.push(xyz);
        updateDrawnPathTrace();
        return;
    }
    const row = point.customdata;
    if (!row) {
        return;
    }
    readout.innerHTML =
        '<b>' + row[0] + '</b><br>' +
        'X: ' + Number(row[1]).toFixed(2) + ' mm&nbsp;&nbsp;' +
        'Y: ' + Number(row[2]).toFixed(2) + ' mm&nbsp;&nbsp;' +
        'Z: ' + Number(row[3]).toFixed(2) + ' mm<br>' +
        'A: ' + Number(row[4]).toFixed(2) + ' deg&nbsp;&nbsp;' +
        'B: ' + Number(row[5]).toFixed(2) + ' deg&nbsp;&nbsp;' +
        'C: ' + Number(row[6]).toFixed(2) + ' deg';
});

plot.addEventListener('wheel', function(event) {
    event.preventDefault();
    const fullScene = plot._fullLayout && plot._fullLayout.scene;
    const currentCamera = fullScene && fullScene.camera ? fullScene.camera : {};
    const currentEye = currentCamera.eye || {x: 1.7, y: -1.5, z: 1.0};
    const zoomFactor = event.deltaY < 0 ? 0.88 : 1.14;
    const nextCamera = {
        eye: {
            x: currentEye.x * zoomFactor,
            y: currentEye.y * zoomFactor,
            z: currentEye.z * zoomFactor
        },
        up: currentCamera.up,
        center: currentCamera.center,
        projection: currentCamera.projection
    };
    Plotly.relayout(plot, {'scene.camera': nextCamera});
}, {passive: false});
