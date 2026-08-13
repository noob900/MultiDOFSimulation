'use strict';

const materials = {
  metric: [
    {name: 'Aluminum', cuttingSpeed: 250, chipLoad: 0.05},
    {name: 'Mild Steel', cuttingSpeed: 90, chipLoad: 0.03},
    {name: 'Stainless Steel', cuttingSpeed: 55, chipLoad: 0.02},
    {name: 'Plastic', cuttingSpeed: 180, chipLoad: 0.08},
    {name: 'Wood', cuttingSpeed: 300, chipLoad: 0.12},
    {name: 'Custom', cuttingSpeed: 120, chipLoad: 0.04}
  ],
  imperial: [
    {name: 'Aluminum', cuttingSpeed: 820, chipLoad: 0.002},
    {name: 'Mild Steel', cuttingSpeed: 295, chipLoad: 0.0012},
    {name: 'Stainless Steel', cuttingSpeed: 180, chipLoad: 0.0008},
    {name: 'Plastic', cuttingSpeed: 590, chipLoad: 0.003},
    {name: 'Wood', cuttingSpeed: 985, chipLoad: 0.005},
    {name: 'Custom', cuttingSpeed: 400, chipLoad: 0.0015}
  ]
};

const defaults = {
  metric: {
    material: 'Aluminum',
    toolDiameter: 10,
    flutes: 2,
    axialDepth: 4,
    radialDepth: 2,
    startPose: [-100, -120, 40, 0, 0, 0],
    endPose: [100, 120, 40, 0, 0, 0],
    workpiecePose: [950, 0, 220, 0, 0, 0],
    stockSize: [320, 360, 80],
    pathWidth: 240,
    weldingClearance: 3,
    weldingStandoff: 2,
    machiningTcp: [300, 0, 0, 0, -90, 0],
    weldingTcp: [451.850464, 0, -85.514587, 0, -24, 0]
  },
  imperial: {
    material: 'Aluminum',
    toolDiameter: 0.375,
    flutes: 2,
    axialDepth: 0.15,
    radialDepth: 0.075,
    startPose: [-3.94, -4.72, 1.57, 0, 0, 0],
    endPose: [3.94, 4.72, 1.57, 0, 0, 0],
    workpiecePose: [37.40, 0, 8.66, 0, 0, 0],
    stockSize: [12.60, 14.17, 3.15],
    pathWidth: 9.45,
    weldingClearance: 0.118,
    weldingStandoff: 0.079,
    machiningTcp: [11.811, 0, 0, 0, -90, 0],
    weldingTcp: [17.789, 0, -3.367, 0, -24, 0]
  }
};

const COMPUTE_STAGE_TIMEOUT_MS = Object.freeze({
  cadToolpath: 60_000,
  robotIk: 60_000
});

const DEFAULT_HOME_JOINTS_DEG = Object.freeze([0, -90, 90, 0, 0, 0]);
const HOME_JOINT_LIMITS_DEG = Object.freeze([
  [-170, 170],
  [-190, 45],
  [-120, 156],
  [-185, 185],
  [-120, 120],
  [-350, 350]
]);

const state = {
  mode: 'machining',
  unitMode: 'metric',
  workpieceAssetId: null,
  workpieceFilename: null,
  weldEdges: [],
  weldEdgeCountTotal: 0,
  weldEdgesTruncated: false,
  selectedWeldEdgeId: null,
  reverseWeldEdge: false,
  weldEdgeSelectionActive: false,
  workpieceFrame: null,
  tcpFromFlange: null,
  surfaceFollowing: false,
  collisionReport: null,
  program: [],
  robotFrames: [],
  playbackFrames: [],
  homeJointsDeg: null,
  figureFrameCount: 0,
  playIndex: 0,
  playTimer: null,
  playing: false,
  animationRequestId: 0,
  programRevision: 0,
  uploadInFlight: false,
  computeInFlight: false,
  activeCompute: null,
  dirty: true,
  metrics: null,
  messages: []
};

const byId = (id) => document.getElementById(id);

const els = {
  operationMode: byId('operationMode'),
  toolType: byId('toolType'),
  material: byId('material'),
  toolDiameter: byId('toolDiameter'),
  flutes: byId('flutes'),
  cuttingSpeed: byId('cuttingSpeed'),
  chipLoad: byId('chipLoad'),
  axialDepth: byId('axialDepth'),
  radialDepth: byId('radialDepth'),
  rpm: byId('rpm'),
  feedRate: byId('feedRate'),
  mrr: byId('mrr'),
  feedUnit: byId('feedUnit'),
  mrrUnit: byId('mrrUnit'),
  rpmFormula: byId('rpmFormula'),
  calcStatus: byId('calcStatus'),
  serverStatus: byId('serverStatus'),
  serverStatusText: byId('serverStatusText'),
  pathType: byId('pathType'),
  pathPoints: byId('pathPoints'),
  pathPasses: byId('pathPasses'),
  pathWidth: byId('pathWidth'),
  pathSummary: byId('pathSummary'),
  robotStatus: byId('robotStatus'),
  robotStatusDot: byId('robotStatusDot'),
  realRobotViewer: byId('realRobotViewer'),
  computeRobot: byId('computeRobot'),
  playPath: byId('playPath'),
  timeline: byId('timeline'),
  frameCounter: byId('frameCounter'),
  playbackSpeed: byId('playbackSpeed'),
  programBody: byId('programBody'),
  messageList: byId('messageList'),
  showFrames: byId('showFrames'),
  showToolpath: byId('showToolpath'),
  showStock: byId('showStock'),
  editTarget: byId('editTarget'),
  transformSpace: byId('transformSpace'),
  transformSnap: byId('transformSnap'),
  transformReadout: byId('transformReadout')
};

Object.assign(els, {
  weldingProcess: byId('weldingProcess'),
  weldingMaterial: byId('weldingMaterial'),
  wireDiameter: byId('wireDiameter'),
  wireFeedSpeed: byId('wireFeedSpeed'),
  weldTravelSpeed: byId('weldTravelSpeed'),
  weldVoltage: byId('weldVoltage'),
  weldCurrent: byId('weldCurrent'),
  shieldingGas: byId('shieldingGas'),
  gasFlow: byId('gasFlow'),
  weldingClearance: byId('weldingClearance'),
  weldingStandoff: byId('weldingStandoff'),
  workpieceFile: byId('workpieceFile'),
  uploadWorkpiece: byId('uploadWorkpiece'),
  workpieceStatus: byId('workpieceStatus'),
  selectWeldEdge: byId('selectWeldEdge'),
  viewportSelectWeldEdge: byId('viewportSelectWeldEdge'),
  viewportWeldEdgeReadout: byId('viewportWeldEdgeReadout'),
  clearWeldEdge: byId('clearWeldEdge'),
  weldEdgeList: byId('weldEdgeList'),
  reverseWeldEdge: byId('reverseWeldEdge'),
  weldEdgeStatus: byId('weldEdgeStatus')
});
els.autoToolSelection = byId('autoToolSelection');
els.autoStockSize = byId('autoStockSize');

const poseAxes = ['X', 'Y', 'Z', 'A', 'B', 'C'];
const startPoseInputs = poseAxes.map((axis) => byId(`start${axis}`));
const endPoseInputs = poseAxes.map((axis) => byId(`end${axis}`));
const workpiecePoseInputs = poseAxes.map((axis) => byId(`workpiece${axis}`));
const tcpPoseInputs = poseAxes.map((axis) => byId(`tcp${axis}`));
const homeJointInputs = Array.from({length: 6}, (_unused, index) => byId(`homeJ${index + 1}`));
const stockSizeInputs = ['X', 'Y', 'Z'].map((axis) => byId(`stockSize${axis}`));
const simulationInputs = [
  els.material,
  els.toolType,
  els.toolDiameter,
  els.flutes,
  els.cuttingSpeed,
  els.chipLoad,
  els.axialDepth,
  els.radialDepth,
  els.pathType,
  els.pathPoints,
  els.pathPasses,
  els.pathWidth,
  els.weldingClearance,
  els.weldingStandoff,
  els.autoToolSelection,
  els.autoStockSize,
  els.weldingProcess,
  els.weldingMaterial,
  els.wireDiameter,
  els.wireFeedSpeed,
  els.weldTravelSpeed,
  els.weldVoltage,
  els.weldCurrent,
  els.shieldingGas,
  els.gasFlow,
  ...startPoseInputs,
  ...endPoseInputs,
  ...homeJointInputs,
  ...stockSizeInputs
];

let cadViewer = null;
let computeLockedControlStates = null;
let resolveCadViewerReady;
const cadViewerReady = new Promise((resolve) => {
  resolveCadViewerReady = resolve;
});

function waitForCadViewer(timeoutMs = 10000) {
  if (cadViewer) {
    return Promise.resolve(cadViewer);
  }
  return new Promise((resolve, reject) => {
    const timeout = window.setTimeout(() => {
      reject(new Error('The CAD viewer did not initialize. Reload the page and try again.'));
    }, timeoutMs);
    cadViewerReady.then((viewer) => {
      window.clearTimeout(timeout);
      resolve(viewer);
    });
  });
}

function initializeCadViewer() {
  if (cadViewer || !window.CadWorkcellViewer) {
    return;
  }
  cadViewer = new window.CadWorkcellViewer(els.realRobotViewer, {
    onTransform: handleCadTransform,
    onSelectionChange: handleCadSelection,
    onWeldEdgeSelection: handleWeldEdgeSelection
  });
  applyCadTransformSettings();
  refreshTransformReadout();
  resolveCadViewerReady(cadViewer);
}

window.addEventListener('cad-workcell-viewer-ready', initializeCadViewer, {once: true});
if (window.CadWorkcellViewer) {
  initializeCadViewer();
}

function setUnitMode(mode) {
  const homeJointsBeforeUnitChange = readHomeJointValues();
  state.unitMode = mode;
  document.querySelectorAll('[data-unit-mode]').forEach((button) => {
    button.classList.toggle('active', button.dataset.unitMode === mode);
  });
  populateMaterials();
  applyDefaults();
  if (homeJointsBeforeUnitChange) {
    setInputValues(homeJointInputs, homeJointsBeforeUnitChange);
  }
  updateUnitLabels();
  updateWeldEdgeUi();
  updateCadUnitControls();
  calculate();
  markProgramDirty('Units changed. Compute the robot program again.');
}

function setOperationMode(mode, resetTool = true) {
  if (!['machining', 'welding'].includes(mode)) {
    return;
  }
  state.mode = mode;
  if (mode !== 'welding') {
    state.weldEdgeSelectionActive = false;
  }
  els.operationMode.value = mode;
  document.querySelectorAll('[data-mode-panel]').forEach((panel) => {
    panel.hidden = panel.dataset.modePanel !== mode;
  });
  document.querySelectorAll('[data-machining-only]').forEach((element) => {
    element.hidden = mode !== 'machining';
  });
  document.querySelectorAll('[data-welding-only]').forEach((element) => {
    element.hidden = mode !== 'welding';
  });
  const welding = mode === 'welding';
  byId('brandSubtitle').textContent = welding
    ? 'Welding parameters, seam programming, inverse kinematics, and robot playback'
    : 'Machining parameters, 6-axis programming, inverse kinematics, and robot playback';
  byId('activeToolLabel').textContent = welding
    ? 'KUKA KR10 R1100 sixx + Fronius MTB500i'
    : 'KUKA KR10 R1100 sixx + Machining cutter';
  byId('workcellTitle').textContent = welding ? 'Robot Welding Cell' : 'Robot Machining Cell';
  byId('metricCycleLabel').textContent = welding ? 'Weld Cycle' : 'Cut Cycle';
  byId('tcpToolStatus').textContent = welding
    ? 'Fronius wire-tip TCP; nozzle leans 60 deg toward TCP +X'
    : 'Machining cutter tip TCP';
  if (!state.computeInFlight) {
    byId('computeText').textContent = welding ? 'Compute Welding Program' : 'Compute Machining Program';
  }
  setPathOptions(mode);
  applyWeldEdgesToViewer();
  updateWeldEdgeUi();
  if (resetTool) {
    const preset = defaults[state.unitMode];
    setInputValues(tcpPoseInputs, welding ? preset.weldingTcp : preset.machiningTcp);
    previewCadPoseFromInputs('tcp');
  }
  refreshTransformReadout();
  calculateActiveProcess();
  markProgramDirty(`${welding ? 'Welding' : 'Machining'} mode selected. Compute the robot program.`);
}

function setPathOptions(mode) {
  const selected = els.pathType.value;
  const options = mode === 'welding'
    ? [
        ['seam_line', 'Projected Line Seam'],
        ['seam_edge', 'Existing CAD Edge / Curve'],
        ['seam_curve', 'Auto-Generated Curved Seam'],
        ['seam_contour', 'Surface Contour Seam']
      ]
    : [
        ['carving_3d', '3D Surface Carving'],
        ['surface_milling', 'Surface Milling'],
        ['clearing', 'Stock Clearing / Roughing'],
        ['contour', 'Contour Milling'],
        ['drilling', 'Drilling Cycle']
      ];
  els.pathType.replaceChildren(...options.map(([value, label]) => {
    const option = document.createElement('option');
    option.value = value;
    option.textContent = label;
    return option;
  }));
  els.pathType.value = options.some(([value]) => value === selected) ? selected : options[0][0];
}

function normalizeWeldEdges(edges) {
  if (!Array.isArray(edges)) {
    return [];
  }
  return edges
    .filter((edge) => edge && edge.id != null && Array.isArray(edge.pointsMm) && edge.pointsMm.length >= 2)
    .map((edge, index) => ({
      id: String(edge.id),
      label: String(edge.label || `Edge ${index + 1}`),
      kind: String(edge.kind || 'feature'),
      lengthMm: Number(edge.lengthMm),
      closed: Boolean(edge.closed),
      pointsMm: edge.pointsMm
    }));
}

function selectedWeldEdge() {
  return state.weldEdges.find((edge) => edge.id === state.selectedWeldEdgeId) || null;
}

function weldEdgeKindLabel(kind) {
  if (kind === 'cad') {
    return 'CAD edge';
  }
  if (kind === 'boundary') {
    return 'mesh boundary';
  }
  if (kind === 'sharp') {
    return 'sharp mesh edge';
  }
  return 'feature edge';
}

function applyWeldEdgesToViewer() {
  cadViewer?.setWeldEdges(state.weldEdges, {
    selectedEdgeId: state.selectedWeldEdgeId,
    enabled: state.mode === 'welding' && state.weldEdgeSelectionActive,
    visible: state.mode === 'welding'
  });
}

function updateWeldEdgeUi() {
  const available = state.mode === 'welding' && state.weldEdges.length > 0 && !state.computeInFlight;
  const selected = selectedWeldEdge();
  const currentOptions = Array.from(els.weldEdgeList.options).slice(1).map((option) => option.value);
  const optionIds = state.weldEdges.map((edge) => edge.id);
  const unitChanged = els.weldEdgeList.dataset.unitMode !== state.unitMode;
  if (
    unitChanged ||
    currentOptions.length !== optionIds.length ||
    currentOptions.some((id, index) => id !== optionIds[index])
  ) {
    const placeholder = document.createElement('option');
    placeholder.value = '';
    placeholder.textContent = state.weldEdges.length ? 'Choose an edge...' : 'No detected edges';
    const options = state.weldEdges.map((edge) => {
      const option = document.createElement('option');
      option.value = edge.id;
      const length = Number.isFinite(edge.lengthMm) ? ` (${formatLengthFromMm(edge.lengthMm)})` : '';
      option.textContent = `${edge.label}${length}`;
      return option;
    });
    els.weldEdgeList.replaceChildren(placeholder, ...options);
    els.weldEdgeList.dataset.unitMode = state.unitMode;
  }
  els.weldEdgeList.disabled = !available;
  els.weldEdgeList.value = selected?.id || '';
  [els.selectWeldEdge, els.viewportSelectWeldEdge].forEach((button) => {
    button.disabled = !available;
    button.classList.toggle('active', available && state.weldEdgeSelectionActive);
    button.setAttribute('aria-pressed', String(available && state.weldEdgeSelectionActive));
  });
  els.selectWeldEdge.textContent = state.weldEdgeSelectionActive ? 'Cancel Edge Picking' : 'Select Edge in 3D';
  els.viewportSelectWeldEdge.textContent = state.weldEdgeSelectionActive
    ? 'Cancel Edge Picking'
    : 'Zoom & Pick Edge';
  els.clearWeldEdge.disabled = !selected;
  els.reverseWeldEdge.disabled = !selected;
  els.reverseWeldEdge.checked = Boolean(selected && state.reverseWeldEdge);

  if (!state.workpieceAssetId) {
    els.weldEdgeStatus.textContent = 'Import a STEP, STP, or STL part to detect selectable edges.';
    els.viewportWeldEdgeReadout.textContent = 'Import a part first';
  } else if (!state.weldEdges.length) {
    els.weldEdgeStatus.textContent =
      'No selectable edges were found. For CAD curves, import STEP/STP; STL only retains open boundaries and sharp creases.';
    els.viewportWeldEdgeReadout.textContent = 'No detected edges';
  } else if (selected) {
    const length = Number.isFinite(selected.lengthMm)
      ? ` | ${formatLengthFromMm(selected.lengthMm)}`
      : '';
    const direction = state.reverseWeldEdge ? ' | reverse direction' : '';
    els.weldEdgeStatus.textContent =
      `${selected.label} selected | ${weldEdgeKindLabel(selected.kind)}${length}${direction}`;
    els.viewportWeldEdgeReadout.textContent = `${selected.label} selected`;
  } else if (state.weldEdgeSelectionActive) {
    els.weldEdgeStatus.textContent =
      `The camera is focused on the part. Click one of ${state.weldEdges.length.toLocaleString()} bright cyan edges.`;
    els.viewportWeldEdgeReadout.textContent =
      `${state.weldEdges.length.toLocaleString()} cyan edges | click one`;
  } else if (state.weldEdgesTruncated) {
    els.weldEdgeStatus.textContent =
      `Showing ${state.weldEdges.length.toLocaleString()} of ` +
      `${state.weldEdgeCountTotal.toLocaleString()} detected edges. Simplify the part if the seam is not listed.`;
    els.viewportWeldEdgeReadout.textContent =
      `${state.weldEdges.length.toLocaleString()} of ${state.weldEdgeCountTotal.toLocaleString()} edges`;
  } else {
    els.weldEdgeStatus.textContent =
      `${state.weldEdges.length.toLocaleString()} selectable edges found. Start 3D edge selection.`;
    els.viewportWeldEdgeReadout.textContent =
      `${state.weldEdges.length.toLocaleString()} edges available`;
  }
}

function setWeldEdgeSelection(active) {
  if (state.computeInFlight && active) {
    return;
  }
  state.weldEdgeSelectionActive = Boolean(active) &&
    state.mode === 'welding' && state.weldEdges.length > 0;
  cadViewer?.setWeldEdgeSelectionEnabled(state.weldEdgeSelectionActive);
  if (state.weldEdgeSelectionActive) {
    const rect = els.realRobotViewer.getBoundingClientRect();
    if (rect.top < 0 || rect.bottom > window.innerHeight) {
      els.realRobotViewer.scrollIntoView({behavior: 'smooth', block: 'center'});
    }
  }
  updateWeldEdgeUi();
}

function handleWeldEdgeSelection(edgeId) {
  if (state.computeInFlight) {
    return;
  }
  const edge = state.weldEdges.find((candidate) => candidate.id === String(edgeId));
  if (!edge) {
    return;
  }
  state.selectedWeldEdgeId = edge.id;
  state.reverseWeldEdge = false;
  state.weldEdgeSelectionActive = false;
  els.pathType.value = 'seam_edge';
  cadViewer?.setSelectedWeldEdge(edge.id);
  cadViewer?.setWeldEdgeSelectionEnabled(false);
  updateWeldEdgeUi();
  markProgramDirty(`${edge.label} selected as the weld seam. Compute the welding program.`);
}

function clearSelectedWeldEdge() {
  if (!state.selectedWeldEdgeId) {
    return;
  }
  state.selectedWeldEdgeId = null;
  state.reverseWeldEdge = false;
  cadViewer?.setSelectedWeldEdge(null);
  updateWeldEdgeUi();
  markProgramDirty('Weld seam selection cleared. Select an edge before computing this operation.');
}

function populateMaterials() {
  els.material.replaceChildren();
  materials[state.unitMode].forEach((material) => {
    const option = document.createElement('option');
    option.value = material.name;
    option.textContent = material.name;
    els.material.appendChild(option);
  });
}

function applyDefaults() {
  const preset = defaults[state.unitMode];
  resetCalculator();
  els.pathType.value = state.mode === 'welding' ? 'seam_line' : 'carving_3d';
  els.pathPoints.value = 90;
  els.pathPasses.value = 8;
  els.pathWidth.value = preset.pathWidth;
  els.weldingClearance.value = preset.weldingClearance;
  els.weldingStandoff.value = preset.weldingStandoff;
  setInputValues(startPoseInputs, preset.startPose);
  setInputValues(endPoseInputs, preset.endPose);
  setInputValues(workpiecePoseInputs, preset.workpiecePose);
  setInputValues(tcpPoseInputs, state.mode === 'welding' ? preset.weldingTcp : preset.machiningTcp);
  setInputValues(homeJointInputs, DEFAULT_HOME_JOINTS_DEG);
  setInputValues(stockSizeInputs, preset.stockSize);
  resetWeldingInputs();
  els.showFrames.checked = true;
  els.showToolpath.checked = true;
  els.showStock.checked = true;
  state.program = [];
  els.pathSummary.textContent = 'Press Compute to generate the path.';
}

function resetCalculator() {
  const preset = defaults[state.unitMode];
  els.material.value = preset.material;
  els.toolDiameter.value = preset.toolDiameter;
  els.flutes.value = preset.flutes;
  els.axialDepth.value = preset.axialDepth;
  els.radialDepth.value = preset.radialDepth;
  applyMaterialPreset();
}

function updateUnitLabels() {
  const metric = state.unitMode === 'metric';
  document.querySelectorAll('[data-unit-for="length"]').forEach((label) => {
    label.textContent = metric ? 'mm' : 'in';
  });
  byId('speedUnit').textContent = metric ? 'm/min' : 'SFM';
  byId('chipUnit').textContent = metric ? 'mm/tooth' : 'IPT';
  els.feedUnit.textContent = metric ? 'mm/min' : 'IPM';
  els.mrrUnit.textContent = metric ? 'mm3/min' : 'in3/min';
  byId('wireFeedUnit').textContent = metric ? 'm/min' : 'in/min';
  byId('weldTravelUnit').textContent = metric ? 'mm/min' : 'in/min';
  els.weldingClearance.max = metric ? '25' : '0.984';
  els.weldingStandoff.max = metric ? '15' : '0.591';
  els.rpmFormula.textContent = metric
    ? 'RPM = (1000 x Vc) / (pi x D)'
    : 'RPM = (12 x SFM) / (pi x D)';
}

function resetWeldingInputs() {
  els.weldingProcess.value = 'gmaw';
  els.weldingMaterial.value = 'steel';
  els.wireDiameter.value = state.unitMode === 'metric' ? 1.2 : 0.047;
  els.wireFeedSpeed.value = state.unitMode === 'metric' ? 8 : 315;
  els.weldTravelSpeed.value = state.unitMode === 'metric' ? 500 : 19.7;
  els.weldVoltage.value = 24;
  els.weldCurrent.value = 220;
  els.shieldingGas.value = 'Ar / CO2 82/18';
  els.gasFlow.value = 16;
  const preset = defaults[state.unitMode];
  els.weldingClearance.value = preset.weldingClearance;
  els.weldingStandoff.value = preset.weldingStandoff;
  calculateWelding();
}

function calculateActiveProcess() {
  if (state.mode === 'welding') {
    calculateWelding();
  } else {
    calculate();
  }
}

function calculateWelding() {
  const diameterInput = numericValue(els.wireDiameter);
  const wireFeedInput = numericValue(els.wireFeedSpeed);
  const travelInput = numericValue(els.weldTravelSpeed);
  const voltage = numericValue(els.weldVoltage);
  const current = numericValue(els.weldCurrent);
  const values = [diameterInput, wireFeedInput, travelInput, voltage, current];
  if (values.some((value) => !Number.isFinite(value) || value <= 0)) {
    byId('weldingCalcStatus').textContent = 'Enter positive wire, speed, voltage, and current values.';
    return;
  }
  const metric = state.unitMode === 'metric';
  const diameterMm = metric ? diameterInput : diameterInput * 25.4;
  const wireFeedMmMin = metric ? wireFeedInput * 1000 : wireFeedInput * 25.4;
  const travelMmMin = metric ? travelInput : travelInput * 25.4;
  const efficiency = {gmaw: 0.8, gtaw: 0.6, laser: 0.9}[els.weldingProcess.value] || 0.8;
  const densityKgMm3 = {steel: 7.85e-6, stainless: 7.9e-6, aluminum: 2.7e-6}[els.weldingMaterial.value] || 7.85e-6;
  const arcPowerKw = voltage * current / 1000;
  const heatInputKjMm = voltage * current * 60 * efficiency / (1000 * travelMmMin);
  const wireAreaMm2 = Math.PI * diameterMm * diameterMm / 4;
  const depositionKgH = wireAreaMm2 * wireFeedMmMin * densityKgMm3 * 60;
  byId('arcPower').textContent = formatNumber(arcPowerKw, 2);
  byId('heatInput').textContent = formatNumber(heatInputKjMm, 3);
  byId('depositionRate').textContent = formatNumber(depositionKgH, 2);
  byId('weldingCalcStatus').textContent = '';
}

function applyMaterialPreset() {
  const material = materials[state.unitMode].find((item) => item.name === els.material.value);
  if (!material) {
    return;
  }
  els.cuttingSpeed.value = material.cuttingSpeed;
  els.chipLoad.value = material.chipLoad;
  calculate();
}

function calculate() {
  const diameter = numericValue(els.toolDiameter);
  const flutes = numericValue(els.flutes);
  const speed = numericValue(els.cuttingSpeed);
  const chip = numericValue(els.chipLoad);
  const ap = numericValue(els.axialDepth);
  const ae = numericValue(els.radialDepth);
  const values = [diameter, flutes, speed, chip, ap, ae];

  if (values.some((value) => !Number.isFinite(value) || value <= 0)) {
    els.calcStatus.textContent = 'All machining inputs must be greater than zero.';
    setOutputs(0, 0, 0);
    return;
  }

  const rpm = state.unitMode === 'metric'
    ? (1000 * speed) / (Math.PI * diameter)
    : (12 * speed) / (Math.PI * diameter);
  const feed = rpm * flutes * chip;
  const mrr = feed * ap * ae;
  els.calcStatus.textContent = '';
  setOutputs(rpm, feed, mrr);
}

function setOutputs(rpm, feed, mrr) {
  els.rpm.textContent = formatNumber(rpm, 0);
  els.feedRate.textContent = formatNumber(feed, state.unitMode === 'metric' ? 0 : 2);
  els.mrr.textContent = formatNumber(mrr, state.unitMode === 'metric' ? 0 : 3);
  els.feedRate.dataset.rawValue = String(feed);
}

function generateProgram() {
  const start = readValues(startPoseInputs);
  const end = readValues(endPoseInputs);
  const workpiecePose = readValues(workpiecePoseInputs);
  const requestedPoints = clampInteger(numericValue(els.pathPoints), 2, 1000);
  const passes = clampInteger(numericValue(els.pathPasses), 2, 60);
  const width = numericValue(els.pathWidth);
  const weldingClearance = numericValue(els.weldingClearance);
  const weldingStandoff = numericValue(els.weldingStandoff);
  const weldingSetupInvalid = state.mode === 'welding' && (
    !Number.isFinite(weldingClearance) || weldingClearance < 0 ||
    !Number.isFinite(weldingStandoff) || weldingStandoff < 0
  );

  if (els.pathType.value === 'seam_edge') {
    const edge = selectedWeldEdge();
    if (!state.workpieceAssetId || !edge) {
      state.program = [];
      state.surfaceFollowing = true;
      state.collisionReport = null;
      els.pathSummary.textContent = 'Select a detected edge on an imported part to define this weld seam.';
      setRobotStatus('Select a weld edge in the 3D view before computing.', 'warning');
      return false;
    }
    if (!workpiecePose || weldingSetupInvalid) {
      setRobotStatus('Enter a valid workpiece pose, torch clearance, and TCP standoff.', 'error');
      return false;
    }
    els.pathPoints.value = requestedPoints;
    state.program = [];
    state.surfaceFollowing = true;
    state.collisionReport = null;
    const edgeLength = Number.isFinite(edge.lengthMm) ? ` | ${formatLengthFromMm(edge.lengthMm)}` : '';
    els.pathSummary.textContent = `${edge.label}${edgeLength} | Geometry-driven weld seam`;
    return true;
  }

  if (!start || !end || !workpiecePose || !Number.isFinite(width) || width <= 0 || weldingSetupInvalid) {
    setRobotStatus('Enter valid program poses, workpiece XYZABC, and path width.', 'error');
    return false;
  }

  els.pathPoints.value = requestedPoints;
  els.pathPasses.value = passes;
  let poses;
  switch (els.pathType.value) {
    case 'seam_line':
      poses = generateLinePath(start, end, requestedPoints);
      break;
    case 'seam_curve':
      poses = generateCurvedPath(start, end, requestedPoints, width);
      break;
    case 'seam_contour':
    case 'contour':
      poses = generateRectanglePath(start, end, requestedPoints);
      break;
    case 'drilling':
      poses = generateDrillingPath(start, end, passes);
      break;
    case 'surface_milling':
    case 'clearing':
    case 'carving_3d':
    default:
      poses = generateRasterPath(start, end, requestedPoints, passes);
      break;
  }
  poses = poses.map((pose) => transformPoseByFrame(pose, workpiecePose));
  poses = orientPosesForTcp(poses);
  if (state.mode === 'welding' && !state.workpieceAssetId && weldingStandoff > 0) {
    poses = poses.map((pose) => offsetPoseAlongTcpZ(pose, weldingStandoff));
  }
  state.program = poses.map((pose, index) => ({
    index,
    pose
  }));
  state.surfaceFollowing = false;
  state.collisionReport = null;
  const travel = cartesianTravel(state.program.map((frame) => frame.pose));
  els.pathSummary.textContent =
    `${state.program.length} poses | ${formatNumber(travel, 1)} ${state.unitMode === 'metric' ? 'mm' : 'in'} | TCP X outward, Z up`;
  return true;
}

async function generateCadProgram(computeRun = null) {
  if (!state.workpieceAssetId) {
    return;
  }
  const workpiecePose = readValues(workpiecePoseInputs);
  if (!workpiecePose) {
    throw new Error('Workpiece XYZABC must contain six valid values.');
  }
  if (state.mode === 'welding' && els.pathType.value === 'seam_edge' && !selectedWeldEdge()) {
    throw new Error('Select a weld edge in the 3D view before generating the selected-edge seam.');
  }
  const diameter = numericValue(els.toolDiameter);
  if (state.mode === 'machining' && (!Number.isFinite(diameter) || diameter <= 0)) {
    throw new Error('Tool diameter must be greater than zero.');
  }
  const toolDiameterMm = state.mode === 'welding'
    ? 1.0
    : state.unitMode === 'metric' ? diameter : diameter * 25.4;
  const weldingClearanceMm = lengthToMm(numericValue(els.weldingClearance));
  const weldingStandoffMm = lengthToMm(numericValue(els.weldingStandoff));
  const {response, payload} = await fetchJsonWithDeadline(
    '/generate-cad-toolpath',
    {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({
        computeId: computeRun?.computeId,
        assetId: state.workpieceAssetId,
        mode: state.mode,
        operation: els.pathType.value,
        pointCount: clampInteger(numericValue(els.pathPoints), 8, 1000),
        passes: clampInteger(numericValue(els.pathPasses), 1, 30),
        toolDiameterMm,
        weldingClearanceMm,
        weldingStandoffMm,
        weldEdgeId: state.selectedWeldEdgeId,
        reverseWeldEdge: state.reverseWeldEdge,
        autoToolSelection: els.autoToolSelection.checked
      })
    },
    {
      controller: computeRun?.controller || new AbortController(),
      timeoutMs: COMPUTE_STAGE_TIMEOUT_MS.cadToolpath,
      stageLabel: 'CAD toolpath generation'
    }
  );
  if (!response.ok || !payload.ok) {
    throw new Error(payload.error || 'CAD toolpath generation failed.');
  }
  const localPoses = state.unitMode === 'metric'
    ? payload.poses
    : payload.poses.map((pose) => [
        pose[0] / 25.4,
        pose[1] / 25.4,
        pose[2] / 25.4,
        ...pose.slice(3)
      ]);
  const transformed = localPoses.map((pose) => transformPoseByFrame(pose, workpiecePose));
  state.program = transformed.map((pose, index) => ({index, pose}));
  state.surfaceFollowing = Boolean(payload.surfaceFollowing);
  state.collisionReport = payload.collision || null;
  if (els.autoStockSize.checked) {
    applyAutomaticStock(payload.stockSizeMm);
  }
  if (state.mode === 'machining' && els.autoToolSelection.checked) {
    applyToolRecommendation(payload.recommendedTool);
  }
  (payload.warnings || []).forEach((warning) => logMessage(warning, 'warning'));
  const travel = cartesianTravel(state.program.map((frame) => frame.pose));
  const clearanceSummary = payload.collision
    ? ` | ${formatLengthFromMm(payload.collision.minimum_tool_clearance_mm)} planned clearance`
    : '';
  els.pathSummary.textContent =
    `${state.program.length} surface poses | ${formatNumber(travel, 1)} ${state.unitMode === 'metric' ? 'mm' : 'in'}${clearanceSummary}`;
  byId('strategyStatus').textContent =
    `${state.workpieceFilename} | ${els.pathType.options[els.pathType.selectedIndex].text}`;
}

function applyAutomaticStock(sizeMm) {
  if (!Array.isArray(sizeMm) || sizeMm.length !== 3) {
    return;
  }
  const values = state.unitMode === 'metric'
    ? sizeMm
    : sizeMm.map((value) => value / 25.4);
  setInputValues(stockSizeInputs, values.map((value) => Number(value.toFixed(3))));
}

function applyToolRecommendation(recommendation) {
  if (!recommendation) {
    return;
  }
  els.toolType.value = recommendation.type;
  const diameter = state.unitMode === 'metric'
    ? recommendation.diameterMm
    : recommendation.diameterMm / 25.4;
  els.toolDiameter.value = Number(diameter.toFixed(state.unitMode === 'metric' ? 2 : 3));
  els.flutes.value = recommendation.flutes;
  byId('toolRecommendation').textContent =
    `${recommendation.label}, ${formatNumber(diameter, state.unitMode === 'metric' ? 2 : 3)} ${state.unitMode === 'metric' ? 'mm' : 'in'}, ${recommendation.flutes} flutes`;
  calculate();
}

function generateCurvedPath(start, end, count, width) {
  return Array.from({length: count}, (_, index) => {
    const progress = index / (count - 1);
    const pose = interpolatePose(start, end, progress);
    pose[1] += Math.sin(progress * Math.PI * 2) * width * 0.18;
    return pose;
  });
}

function generateDrillingPath(start, end, gridSize) {
  const poses = [];
  const count = Math.max(2, Math.min(6, gridSize));
  for (let row = 0; row < count; row++) {
    for (let column = 0; column < count; column++) {
      const x = lerp(start[0], end[0], column / (count - 1));
      const y = lerp(start[1], end[1], row / (count - 1));
      const surfaceZ = lerp(start[2], end[2], row / (count - 1));
      const template = interpolatePose(start, end, (row * count + column) / (count * count - 1));
      poses.push(
        [x, y, surfaceZ + 18, ...template.slice(3)],
        [x, y, surfaceZ, ...template.slice(3)],
        [x, y, surfaceZ - Math.max(5, numericValue(els.axialDepth)), ...template.slice(3)],
        [x, y, surfaceZ + 18, ...template.slice(3)]
      );
    }
  }
  return poses;
}

function transformPoseByFrame(pose, framePose) {
  const rotation = rotationFromAbc(framePose.slice(3));
  const local = pose.slice(0, 3);
  const transformed = rotation.map((row, axis) =>
    dot(row, local) + framePose[axis]
  );
  const localRotation = rotationFromAbc(pose.slice(3));
  const composedRotation = multiplyRotation(rotation, localRotation);
  return [...transformed, ...abcFromRotation(composedRotation)];
}

function multiplyRotation(left, right) {
  return left.map((row) =>
    right[0].map((_value, column) =>
      row.reduce((sum, value, index) => sum + value * right[index][column], 0)
    )
  );
}

function generateLinePath(start, end, count) {
  return Array.from({length: count}, (_, index) => interpolatePose(start, end, index / (count - 1)));
}

function generateRasterPath(start, end, requestedCount, passes) {
  passes = Math.min(passes, Math.floor(requestedCount / 2));
  const basePointsPerPass = Math.floor(requestedCount / passes);
  const extraPoints = requestedCount % passes;
  const poses = [];
  for (let row = 0; row < passes; row++) {
    const pointsPerPass = basePointsPerPass + (row < extraPoints ? 1 : 0);
    const rowBlend = passes === 1 ? 0 : row / (passes - 1);
    for (let column = 0; column < pointsPerPass; column++) {
      const columnBlend = column / (pointsPerPass - 1);
      const xBlend = row % 2 === 0 ? columnBlend : 1 - columnBlend;
      const progress = poses.length / (requestedCount - 1);
      const pose = interpolatePose(start, end, progress);
      pose[0] = lerp(start[0], end[0], xBlend);
      pose[1] = lerp(start[1], end[1], rowBlend);
      poses.push(pose);
    }
  }
  return poses;
}

function generateRectanglePath(start, end, count) {
  const corners = [
    [start[0], start[1]],
    [end[0], start[1]],
    [end[0], end[1]],
    [start[0], end[1]],
    [start[0], start[1]]
  ];
  return Array.from({length: count}, (_, index) => {
    const progress = index / (count - 1);
    const perimeterPosition = progress * 4;
    const segment = Math.min(3, Math.floor(perimeterPosition));
    const segmentBlend = perimeterPosition - segment;
    const pose = interpolatePose(start, end, progress);
    pose[0] = lerp(corners[segment][0], corners[segment + 1][0], segmentBlend);
    pose[1] = lerp(corners[segment][1], corners[segment + 1][1], segmentBlend);
    return pose;
  });
}

function generateHelixPath(start, end, count, radius) {
  const centerX = (start[0] + end[0]) * 0.5;
  const centerY = (start[1] + end[1]) * 0.5;
  const turns = Math.max(2, Math.round(numericValue(els.pathPasses)));
  return Array.from({length: count}, (_, index) => {
    const progress = index / (count - 1);
    const angle = progress * Math.PI * 2 * turns;
    const pose = interpolatePose(start, end, progress);
    pose[0] = centerX + radius * Math.cos(angle);
    pose[1] = centerY + radius * Math.sin(angle);
    return pose;
  });
}

function interpolatePose(start, end, blend) {
  return start.map((value, axis) => {
    if (axis < 3) {
      return lerp(value, end[axis], blend);
    }
    const delta = ((end[axis] - value + 540) % 360) - 180;
    return value + delta * blend;
  });
}

function offsetPoseAlongTcpZ(pose, distance) {
  const rotation = rotationFromAbc(pose.slice(3));
  return [
    pose[0] + rotation[0][2] * distance,
    pose[1] + rotation[1][2] * distance,
    pose[2] + rotation[2][2] * distance,
    ...pose.slice(3)
  ];
}

function orientPosesForTcp(poses) {
  return poses.map((pose) => {
    let toolX = normalizeVector([pose[0], pose[1], 0]);
    if (vectorLength(toolX) < 1e-9) {
      toolX = [1, 0, 0];
    }
    const toolZ = [0, 0, 1];
    const toolY = normalizeVector(cross(toolZ, toolX));
    const rotation = [
      [toolX[0], toolY[0], toolZ[0]],
      [toolX[1], toolY[1], toolZ[1]],
      [toolX[2], toolY[2], toolZ[2]]
    ];
    return [...pose.slice(0, 3), ...abcFromRotation(rotation)];
  });
}

function rotationFromAbc([aDeg, bDeg, cDeg]) {
  const [a, b, c] = [aDeg, bDeg, cDeg].map((value) => value * Math.PI / 180);
  const [ca, sa, cb, sb, cc, sc] = [
    Math.cos(a), Math.sin(a), Math.cos(b), Math.sin(b), Math.cos(c), Math.sin(c)
  ];
  return [
    [ca * cb, ca * sb * sc - sa * cc, ca * sb * cc + sa * sc],
    [sa * cb, sa * sb * sc + ca * cc, sa * sb * cc - ca * sc],
    [-sb, cb * sc, cb * cc]
  ];
}

function abcFromRotation(rotation) {
  const b = Math.asin(Math.max(-1, Math.min(1, -rotation[2][0])));
  const a = Math.atan2(rotation[1][0], rotation[0][0]);
  const c = Math.atan2(rotation[2][1], rotation[2][2]);
  return [a, b, c].map((value) => value * 180 / Math.PI);
}

function playbackFrameForAnimationIndex(animationIndex = state.playIndex) {
  if (state.playbackFrames.length) {
    const playbackIndex = state.figureFrameCount <= 1
      ? 0
      : Math.round(animationIndex / (state.figureFrameCount - 1) * (state.playbackFrames.length - 1));
    return state.playbackFrames[Math.max(0, Math.min(state.playbackFrames.length - 1, playbackIndex))];
  }
  if (!state.robotFrames.length) {
    return null;
  }
  const solvedIndex = state.figureFrameCount <= 1
    ? 0
    : Math.round(animationIndex / (state.figureFrameCount - 1) * (state.robotFrames.length - 1));
  return state.robotFrames[Math.max(0, Math.min(state.robotFrames.length - 1, solvedIndex))];
}

function namedFramePose(frame, name) {
  return frame?.frame_origins?.find((record) => record.name === name)?.xyzabc || null;
}

function cadViewerContext(animationIndex = state.playIndex) {
  const frame = playbackFrameForAnimationIndex(animationIndex);
  return {
    unitMode: state.unitMode,
    workpieceWorldPose: state.workpieceFrame || readValues(workpiecePoseInputs),
    flangeWorldPose: namedFramePose(frame, 'Robot flange'),
    tcpWorldPose: namedFramePose(frame, 'TCP')
  };
}

function handleCadSelection(target) {
  els.editTarget.value = target;
  refreshTransformReadout(target);
}

function handleCadTransform({target, pose, phase}) {
  if (!Array.isArray(pose) || pose.length !== 6 || !pose.every(Number.isFinite)) {
    return;
  }
  if (state.computeInFlight) {
    return;
  }
  const inputs = target === 'tcp' ? tcpPoseInputs : workpiecePoseInputs;
  const label = target === 'tcp' ? 'TCP pose' : 'Workpiece pose';
  if (phase === 'start') {
    pausePlayback();
    setRobotStatus(`${label} is being edited. Press Compute when placement is ready.`, 'warning');
    return;
  }

  setInputValues(inputs, pose.map((value, index) =>
    Number(value.toFixed(index < 3 ? 4 : 3))
  ));
  refreshTransformReadout(target, pose);
  if (phase === 'change') {
    return;
  }

  markProgramDirty(`${label} changed. Press Compute to generate the path and update IK.`);
}

function previewCadPoseFromInputs(target) {
  if (!cadViewer) {
    return;
  }
  const inputs = target === 'tcp' ? tcpPoseInputs : workpiecePoseInputs;
  const pose = readValues(inputs);
  if (!pose) {
    return;
  }
  cadViewer.previewPose(target, pose, cadViewerContext());
  refreshTransformReadout(target, pose);
}

function refreshTransformReadout(target = els.editTarget.value, pose = null) {
  const values = pose || readValues(target === 'tcp' ? tcpPoseInputs : workpiecePoseInputs);
  if (!values) {
    els.transformReadout.textContent = `${target === 'tcp' ? 'TCP' : 'Workpiece'} XYZABC`;
    return;
  }
  const decimals = state.unitMode === 'metric' ? 1 : 3;
  const formatted = values.map((value, index) => formatNumber(value, index < 3 ? decimals : 1));
  els.transformReadout.textContent =
    `${target === 'tcp' ? 'TCP / Tool' : 'Workpiece'} | ` +
    `X ${formatted[0]}  Y ${formatted[1]}  Z ${formatted[2]}  ` +
    `A ${formatted[3]}  B ${formatted[4]}  C ${formatted[5]}`;
}

function applyCadTransformSettings() {
  if (!cadViewer) {
    return;
  }
  cadViewer.selectTarget(els.editTarget.value, false);
  const activeMode = document.querySelector('[data-transform-mode].active')?.dataset.transformMode || 'translate';
  cadViewer.setTransformMode(activeMode);
  cadViewer.setTransformSpace(els.transformSpace.value);
  const snap = els.transformSnap.value;
  const imperial = state.unitMode === 'imperial';
  const presets = {
    off: [Number.NaN, Number.NaN],
    fine: [imperial ? 1.27 : 1, 1],
    normal: [imperial ? 6.35 : 5, 5],
    coarse: [imperial ? 12.7 : 10, 15]
  };
  cadViewer.setSnap(...(presets[snap] || presets.off));
}

function updateCadUnitControls() {
  const imperial = state.unitMode === 'imperial';
  const options = els.transformSnap.options;
  options[1].textContent = imperial ? '0.05 in / 1 deg' : '1 mm / 1 deg';
  options[2].textContent = imperial ? '0.25 in / 5 deg' : '5 mm / 5 deg';
  options[3].textContent = imperial ? '0.5 in / 15 deg' : '10 mm / 15 deg';
  applyCadTransformSettings();
  refreshTransformReadout();
}

function cross(left, right) {
  return [
    left[1] * right[2] - left[2] * right[1],
    left[2] * right[0] - left[0] * right[2],
    left[0] * right[1] - left[1] * right[0]
  ];
}

function dot(left, right) {
  return left.reduce((total, value, index) => total + value * right[index], 0);
}

function vectorLength(vector) {
  return Math.hypot(...vector);
}

function normalizeVector(vector) {
  const length = vectorLength(vector);
  return length < 1e-12 ? [0, 0, 0] : vector.map((value) => value / length);
}

function cartesianTravel(poses) {
  let travel = 0;
  for (let index = 1; index < poses.length; index++) {
    const previous = poses[index - 1];
    const current = poses[index];
    travel += Math.hypot(current[0] - previous[0], current[1] - previous[1], current[2] - previous[2]);
  }
  return travel;
}

function stopComputeStageStatus(run) {
  if (run?.statusTimer) {
    window.clearInterval(run.statusTimer);
    run.statusTimer = null;
  }
}

function beginComputeStage(run, label, step, totalSteps, timeoutMs) {
  stopComputeStageStatus(run);
  run.stageLabel = label;
  run.stageStartedAt = performance.now();
  const refreshStatus = () => {
    if (state.activeCompute !== run || run.controller.signal.aborted) {
      stopComputeStageStatus(run);
      return;
    }
    const elapsedSeconds = Math.max(0, Math.floor((performance.now() - run.stageStartedAt) / 1000));
    const timeoutSeconds = Math.round(timeoutMs / 1000);
    setRobotStatus(
      `${label} | step ${step}/${totalSteps} | ${elapsedSeconds}s elapsed (limit ${timeoutSeconds}s)`,
      'working'
    );
  };
  refreshStatus();
  run.statusTimer = window.setInterval(refreshStatus, 5000);
}

function timeoutErrorForStage(label, timeoutMs) {
  const error = new Error(
    `${label} timed out after ${Math.round(timeoutMs / 1000)} seconds. ` +
    'Reduce Path Points or try the compute again.'
  );
  error.name = 'TimeoutError';
  return error;
}

async function fetchJsonWithDeadline(
  url,
  options,
  {controller = new AbortController(), timeoutMs, stageLabel}
) {
  let timeoutError = null;
  const timeoutId = window.setTimeout(() => {
    timeoutError = timeoutErrorForStage(stageLabel, timeoutMs);
    controller.abort();
  }, timeoutMs);
  try {
    const response = await fetch(url, {...options, signal: controller.signal});
    let payload;
    try {
      payload = await response.json();
    } catch (_error) {
      throw new Error(`${stageLabel} returned an invalid server response.`);
    }
    return {response, payload};
  } catch (error) {
    if (timeoutError) {
      throw timeoutError;
    }
    throw error;
  } finally {
    window.clearTimeout(timeoutId);
  }
}

function computeId() {
  if (globalThis.crypto?.randomUUID) {
    return globalThis.crypto.randomUUID();
  }
  return `compute-${Date.now()}-${Math.random().toString(16).slice(2)}`;
}

async function requestServerComputeStop(run) {
  if (!run?.computeId) {
    return {ok: true, stopped: true};
  }
  if (!run.stopPromise) {
    run.stopPromise = (async () => {
      const stopDeadline = performance.now() + 10_000;
      while (true) {
        const {response, payload} = await fetchJsonWithDeadline(
          '/cancel-compute',
          {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({computeId: run.computeId})
          },
          {
            controller: new AbortController(),
            timeoutMs: 3_000,
            stageLabel: 'Stopping computation'
          }
        );
        if (!response.ok || !payload.ok) {
          throw new Error(payload.error || 'The server could not stop the computation.');
        }
        if (payload.stopped) {
          return payload;
        }
        if (performance.now() >= stopDeadline) {
          throw new Error('The server did not confirm that computation stopped within 10 seconds.');
        }
        await new Promise((resolve) => window.setTimeout(resolve, 100));
      }
    })();
  }
  return run.stopPromise;
}

function cancelActiveCompute(message = 'Computation stopped. Press Compute to start again.') {
  const run = state.activeCompute;
  if (!run || run.controller.signal.aborted) {
    return Promise.resolve(false);
  }
  run.abortKind = 'user';
  run.abortMessage = message;
  stopComputeStageStatus(run);
  setRobotStatus('Stopping computation...', 'working');
  const stopped = requestServerComputeStop(run);
  run.controller.abort();
  return stopped
    .then(() => {
      setRobotStatus(message, 'warning');
      logMessage(message, 'warning');
      return true;
    })
    .catch((error) => {
      setRobotStatus(`Stop failed: ${error.message}`, 'error');
      logMessage(`Stop failed: ${error.message}`, 'error');
      return false;
    });
}

async function computeRobotProgram() {
  if (state.uploadInFlight) {
    setRobotStatus('Wait for the workpiece import to finish before computing.', 'warning');
    return false;
  }
  if (state.computeInFlight) {
    return false;
  }
  if (state.mode === 'welding' && els.pathType.value === 'seam_edge' && !selectedWeldEdge()) {
    setRobotStatus('Click Zoom & Pick Edge above the 3D view before computing.', 'warning');
    return false;
  }
  const homeJoints = readValidHomeJoints();
  if (!homeJoints) {
    return false;
  }
  const tcpPose = readValues(tcpPoseInputs);
  if (!tcpPose) {
    setRobotStatus('Flange-to-TCP pose must contain six valid XYZABC values.', 'error');
    return false;
  }
  if (!state.workpieceAssetId && !generateProgram()) {
    return false;
  }
  if (window.location.protocol === 'file:') {
    setRobotStatus('Open this page through cnc_workstation/server.py to run IK.', 'error');
    logMessage('Robot server is unavailable because the page was opened as a file.', 'error');
    return false;
  }

  const computeRevision = state.programRevision;
  const computeRun = {
    computeId: computeId(),
    controller: new AbortController(),
    abortKind: null,
    abortMessage: '',
    statusTimer: null,
    stageLabel: '',
    stageStartedAt: performance.now()
  };
  state.computeInFlight = true;
  state.activeCompute = computeRun;
  stopPlayback(false);
  setComputeLoading(true);

  try {
    const totalStages = state.workpieceAssetId ? 2 : 1;
    if (state.workpieceAssetId) {
      beginComputeStage(
        computeRun,
        'Generating the geometry-driven toolpath',
        1,
        totalStages,
        COMPUTE_STAGE_TIMEOUT_MS.cadToolpath
      );
      await generateCadProgram(computeRun);
    }
    if (computeRevision !== state.programRevision) {
      return false;
    }
    beginComputeStage(
      computeRun,
      `Solving ${state.mode} IK for ${state.program.length} programmed poses`,
      totalStages,
      totalStages,
      COMPUTE_STAGE_TIMEOUT_MS.robotIk
    );
    logMessage(`${state.mode === 'welding' ? 'Welding' : 'Machining'} IK solve started for ${state.program.length} poses.`);
    const {response, payload} = await fetchJsonWithDeadline(
      '/solve-robot-ik',
      {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({
          unitMode: state.unitMode,
          computeId: computeRun.computeId,
          mode: state.mode,
          poses: state.program.map((frame) => frame.pose),
          feedRate: activeTravelRate(),
          stock: readStock(),
          tcpPose,
          homeJoints,
          useProgramOrientation: state.surfaceFollowing,
          weldingClearanceMm: lengthToMm(numericValue(els.weldingClearance))
        })
      },
      {
        controller: computeRun.controller,
        timeoutMs: COMPUTE_STAGE_TIMEOUT_MS.robotIk,
        stageLabel: 'Robot IK solve'
      }
    );
    if (!response.ok || !payload.ok) {
      throw new Error(payload.error || 'Robot IK solve failed.');
    }
    if (computeRevision !== state.programRevision) {
      return false;
    }

    state.robotFrames = payload.frames || [];
    state.playbackFrames = payload.playback_frames || [];
    state.figureFrameCount = state.playbackFrames.length || (
      payload.figure && payload.figure.frames
        ? payload.figure.frames.length
        : state.robotFrames.length
    );
    state.homeJointsDeg = payload.home_joints_deg || [...homeJoints];
    state.metrics = payload.metrics || null;
    state.collisionReport = payload.collision || state.collisionReport;
    state.workpieceFrame = payload.workpiece_frame || null;
    state.tcpFromFlange = payload.tcp_from_flange || null;
    state.playIndex = 0;
    state.dirty = false;
    await renderRobotFigure(payload.figure);
    updateMetrics(payload.metrics);
    if (payload.collision) {
      const travel = cartesianTravel(state.program.map((frame) => frame.pose));
      els.pathSummary.textContent =
        `${state.program.length} surface poses | ${formatNumber(travel, 1)} ` +
        `${state.unitMode === 'metric' ? 'mm' : 'in'} | ` +
        `${formatLengthFromMm(payload.collision.minimum_tool_clearance_mm)} verified clearance`;
    }
    addHomeToPathSummary();
    renderProgramTable();
    updateFrameReadout(0);
    configureTimeline();
    applySceneVisibility();

    if (payload.warnings && payload.warnings.length) {
      payload.warnings.forEach((warning) => logMessage(warning, 'warning'));
      setRobotStatus(
        `Program complete with Home start/end and ${payload.warnings.length} warning(s). Review Messages.`,
        'warning'
      );
    } else {
      setRobotStatus(
        `Robot program ready: Home, ${state.robotFrames.length} process targets, then Home; ` +
          `${state.figureFrameCount} playback frames.`,
        'ready'
      );
      logMessage(`IK solved. Maximum TCP error ${formatNumber(payload.metrics.max_tcp_error_mm, 2)} mm.`);
      if (payload.collision) {
        logMessage(
          `Collision check clear across ${payload.collision.checked_frames} swept-motion samples; ` +
          `minimum torch clearance ${formatLengthFromMm(payload.collision.minimum_tool_clearance_mm)}.`
        );
      }
    }
    return true;
  } catch (error) {
    if (computeRun.controller.signal.aborted && error.name !== 'TimeoutError') {
      if (computeRun.stopPromise) {
        await computeRun.stopPromise.catch(() => null);
      }
      return false;
    }
    if (error.name === 'TimeoutError') {
      computeRun.abortKind = 'timeout';
      await requestServerComputeStop(computeRun).catch(() => null);
    }
    setRobotStatus(`Compute failed: ${error.message}`, 'error');
    logMessage(`Compute failed: ${error.message}`, 'error');
    return false;
  } finally {
    stopComputeStageStatus(computeRun);
    if (state.activeCompute === computeRun) {
      state.activeCompute = null;
      state.computeInFlight = false;
      setComputeLoading(false);
    }
  }
}

function activeTravelRate() {
  if (state.mode === 'welding') {
    return numericValue(els.weldTravelSpeed);
  }
  return Number(els.feedRate.dataset.rawValue || 0);
}

function readStock() {
  const pose = readValues(workpiecePoseInputs);
  const size = readValues(stockSizeInputs);
  if (!pose || !size || size.some((value) => value <= 0)) {
    throw new Error('Workpiece pose and stock size must contain valid values.');
  }
  return {
    visible: els.showStock.checked,
    pose,
    size,
    assetId: state.workpieceAssetId
  };
}

async function uploadWorkpiece() {
  if (state.uploadInFlight) {
    return false;
  }
  const file = els.workpieceFile.files[0];
  if (!file) {
    setRobotStatus('Choose a STEP, STP, or STL workpiece file first.', 'warning');
    return false;
  }
  const extension = file.name.toLowerCase().match(/\.[^.]+$/)?.[0];
  if (!['.step', '.stp', '.stl'].includes(extension)) {
    setRobotStatus('Choose a STEP, STP, or STL workpiece file.', 'error');
    return false;
  }
  state.programRevision += 1;
  state.dirty = true;
  state.uploadInFlight = true;
  els.uploadWorkpiece.disabled = true;
  els.workpieceFile.disabled = true;
  els.computeRobot.disabled = true;
  els.workpieceStatus.textContent = `Importing ${file.name}...`;
  let imported = false;
  try {
    const response = await fetch(`/upload-workpiece?filename=${encodeURIComponent(file.name)}`, {
      method: 'POST',
      headers: {'Content-Type': 'application/octet-stream'},
      body: file
    });
    const payload = await response.json();
    if (!response.ok || !payload.ok) {
      throw new Error(payload.error || 'Workpiece import failed.');
    }
    state.workpieceAssetId = payload.assetId;
    state.workpieceFilename = payload.filename;
    state.weldEdges = normalizeWeldEdges(payload.weldEdges);
    state.weldEdgeCountTotal = Math.max(
      state.weldEdges.length,
      Number(payload.weldEdgeCountTotal) || 0
    );
    state.weldEdgesTruncated = Boolean(
      payload.weldEdgesTruncated || state.weldEdgeCountTotal > state.weldEdges.length
    );
    state.selectedWeldEdgeId = null;
    state.reverseWeldEdge = false;
    state.weldEdgeSelectionActive = false;
    state.workpieceFrame = null;
    if (els.autoStockSize.checked) {
      applyAutomaticStock(payload.stockSizeMm || payload.sizeMm);
    }
    if (state.mode === 'machining' && els.autoToolSelection.checked) {
      applyToolRecommendation(payload.recommendedTool);
    }
    const edgeSummary = state.weldEdges.length
      ? ` | ${state.weldEdges.length.toLocaleString()}` +
        `${state.weldEdgesTruncated ? ` of ${state.weldEdgeCountTotal.toLocaleString()}` : ''} weld edges`
      : ' | no weld edges found';
    els.workpieceStatus.textContent =
      `${payload.filename} | ${payload.triangles.toLocaleString()} triangles | ` +
      `${payload.vertices.toLocaleString()} vertices${edgeSummary}`;
    logMessage(
      `Imported ${payload.filename} (${payload.triangles.toLocaleString()} triangles, ` +
      `${state.weldEdges.length.toLocaleString()} selectable weld edges).`
    );
    markProgramDirty('Workpiece imported. Verify the setup, then press Compute.');
    if (payload.previewFigure) {
      state.robotFrames = [];
      state.playbackFrames = [];
      state.homeJointsDeg = null;
      state.figureFrameCount = 0;
      state.playIndex = 0;
      state.metrics = null;
      resetMetrics();
      setJointValues([]);
      els.programBody.replaceChildren();
      byId('frameOriginsBody').replaceChildren();
      await renderRobotFigure(payload.previewFigure);
      configureTimeline();
    } else {
      applyWeldEdgesToViewer();
    }
    setWeldEdgeSelection(state.weldEdgeSelectionActive);
    imported = true;
  } catch (error) {
    els.workpieceStatus.textContent = 'Import failed';
    setRobotStatus(`Workpiece import failed: ${error.message}`, 'error');
    logMessage(`Workpiece import failed: ${error.message}`, 'error');
  } finally {
    state.uploadInFlight = false;
    els.uploadWorkpiece.disabled = false;
    els.workpieceFile.disabled = false;
    els.computeRobot.disabled = state.computeInFlight;
  }
  if (imported) {
    const setupMessage = state.mode === 'welding' && state.weldEdges.length
      ? 'Workpiece imported. Select a welding strategy or edge, verify the setup, then press Compute.'
      : 'Workpiece imported. Verify the setup, then press Compute.';
    setRobotStatus(setupMessage, 'warning');
    return true;
  }
  return false;
}

async function renderRobotFigure(figure) {
  if (!figure) {
    throw new Error('Robot server returned no 3D figure.');
  }
  state.animationRequestId += 1;
  const viewer = await waitForCadViewer();
  viewer.setFigure(figure, cadViewerContext(0));
  viewer.setWeldEdges(state.weldEdges, {
    selectedEdgeId: state.selectedWeldEdgeId,
    enabled: state.mode === 'welding' && state.weldEdgeSelectionActive,
    visible: state.mode === 'welding'
  });
  if (!state.weldEdgeSelectionActive) {
    viewer.selectTarget(els.editTarget.value, false);
  }
  applyCadTransformSettings();
  refreshTransformReadout();
}

function clearRobotFigure() {
  state.animationRequestId += 1;
  if (cadViewer) {
    cadViewer.clear();
    return;
  }
  const placeholder = document.createElement('div');
  placeholder.className = 'viewer-placeholder';
  placeholder.textContent = 'The KUKA robot cell will appear here after IK is computed.';
  els.realRobotViewer.replaceChildren(placeholder);
}

function configureTimeline() {
  els.timeline.min = '0';
  els.timeline.max = String(Math.max(0, state.figureFrameCount - 1));
  els.timeline.value = '0';
  els.timeline.disabled = state.figureFrameCount === 0;
  updateFrameCounter();
}

function togglePlayback() {
  if (!hasSolvedRobot()) {
    setRobotStatus('Press Compute Robot Program before starting playback.', 'warning');
    return;
  }
  if (state.playing) {
    pausePlayback();
    return;
  }
  state.playing = true;
  els.playPath.textContent = 'Pause';
  schedulePlaybackFrame();
}

function schedulePlaybackFrame() {
  if (!state.playing) {
    return;
  }
  const speed = Math.max(0.1, Number(els.playbackSpeed.value));
  const delay = Math.max(18, 48 / speed);
  state.playTimer = window.setTimeout(async () => {
    const nextIndex = state.playIndex + 1;
    if (nextIndex >= state.figureFrameCount) {
      pausePlayback();
      setRobotStatus('Program playback complete.', 'ready');
      return;
    }
    await goToFrame(nextIndex);
    schedulePlaybackFrame();
  }, delay);
}

function pausePlayback() {
  state.playing = false;
  if (state.playTimer) {
    window.clearTimeout(state.playTimer);
    state.playTimer = null;
  }
  els.playPath.textContent = 'Play';
}

function stopPlayback(resetFrame = true) {
  pausePlayback();
  if (resetFrame && hasSolvedRobot()) {
    void goToFrame(0);
  }
}

async function goToFrame(index) {
  if (!hasSolvedRobot()) {
    return;
  }
  const nextIndex = Math.max(0, Math.min(state.figureFrameCount - 1, Math.round(index)));
  const requestId = ++state.animationRequestId;
  state.playIndex = nextIndex;
  els.timeline.value = String(nextIndex);
  updateFrameCounter();
  cadViewer.setFrame(nextIndex, cadViewerContext(nextIndex));
  updateFrameReadout(nextIndex);
  if (requestId !== state.animationRequestId) {
    return;
  }
  applySceneVisibility();
}

function stepPlayback(delta) {
  pausePlayback();
  void goToFrame(state.playIndex + delta);
}

function updateFrameCounter() {
  const shown = state.figureFrameCount ? state.playIndex + 1 : 0;
  els.frameCounter.textContent = `${shown} / ${state.figureFrameCount}`;
}

function updateFrameReadout(animationIndex) {
  const frame = playbackFrameForAnimationIndex(animationIndex);
  if (!frame) {
    setJointValues([]);
    renderFrameOrigins([]);
    return;
  }
  setJointValues(frame.q_deg || []);
  renderFrameOrigins(frame.frame_origins || []);
  const solvedIndex = processFrameIndexForPlayback(frame, animationIndex);
  document.querySelectorAll('#programBody tr').forEach((row) => {
    row.classList.toggle('current', solvedIndex !== null && Number(row.dataset.frameIndex) === solvedIndex);
  });
  const currentRow = solvedIndex === null
    ? null
    : document.querySelector(`#programBody tr[data-frame-index="${solvedIndex}"]`);
  if (currentRow && byId('programTab').classList.contains('active')) {
    const tableViewport = byId('programTab');
    const rowTop = currentRow.offsetTop;
    const rowBottom = rowTop + currentRow.offsetHeight;
    if (rowTop < tableViewport.scrollTop) {
      tableViewport.scrollTop = rowTop;
    } else if (rowBottom > tableViewport.scrollTop + tableViewport.clientHeight) {
      tableViewport.scrollTop = rowBottom - tableViewport.clientHeight;
    }
  }
}

function processFrameIndexForPlayback(frame, animationIndex) {
  if (!state.playbackFrames.length) {
    if (!state.robotFrames.length) {
      return null;
    }
    return state.figureFrameCount <= 1
      ? 0
      : Math.round(animationIndex / (state.figureFrameCount - 1) * (state.robotFrames.length - 1));
  }
  if (frame.phase !== 'process') {
    return null;
  }
  if (frame.program_index !== undefined && frame.program_index !== null) {
    const match = state.robotFrames.findIndex(
      (processFrame) => String(processFrame.program_index) === String(frame.program_index)
    );
    if (match >= 0) {
      return match;
    }
  }
  if (
    Number.isInteger(frame.process_frame_index) &&
    frame.process_frame_index >= 0 &&
    frame.process_frame_index < state.robotFrames.length
  ) {
    return frame.process_frame_index;
  }
  return null;
}

function renderFrameOrigins(frameOrigins) {
  const records = [...frameOrigins];
  if (state.workpieceFrame) {
    records.splice(1, 0, {name: 'Workpiece', xyzabc: state.workpieceFrame});
  }
  const fragment = document.createDocumentFragment();
  records.forEach((record) => {
    const row = document.createElement('tr');
    const values = [record.name, ...(record.xyzabc || [])];
    values.forEach((value, index) => {
      const cell = document.createElement('td');
      cell.textContent = index === 0 ? value : formatNumber(Number(value), 3);
      row.appendChild(cell);
    });
    fragment.appendChild(row);
  });
  byId('frameOriginsBody').replaceChildren(fragment);
}

function setJointValues(values) {
  for (let index = 0; index < 6; index++) {
    byId(`joint${index + 1}`).textContent = Number.isFinite(values[index])
      ? formatNumber(values[index], 2)
      : '--';
  }
}

function renderProgramTable() {
  const fragment = document.createDocumentFragment();
  state.robotFrames.forEach((frame, solvedIndex) => {
    const row = document.createElement('tr');
    row.dataset.frameIndex = String(solvedIndex);
    const values = [
      frame.program_index,
      ...(frame.pose || []),
      ...(frame.q_deg || [])
    ];
    values.forEach((value, index) => {
      const cell = document.createElement('td');
      cell.textContent = index === 0 ? String(value) : formatNumber(value, 2);
      row.appendChild(cell);
    });
    fragment.appendChild(row);
  });
  els.programBody.replaceChildren(fragment);
}

function updateMetrics(metrics) {
  if (!metrics) {
    return;
  }
  byId('metricProgram').textContent = String(metrics.program_poses);
  byId('metricIk').textContent = String(metrics.ik_poses);
  byId('metricTravel').textContent = `${formatNumber(metrics.travel, 1)} ${metrics.travel_unit}`;
  byId('metricCycle').textContent = formatDuration(metrics.cycle_time_s);
  byId('metricJointStep').textContent = `${formatNumber(metrics.max_joint_step_deg, 1)} deg`;
  byId('metricTcpError').textContent = `${formatNumber(metrics.max_tcp_error_mm, 2)} mm`;
  byId('metricToolClearance').textContent = Number.isFinite(metrics.minimum_tool_clearance_mm)
    ? formatLengthFromMm(metrics.minimum_tool_clearance_mm)
    : '--';
}

function resetMetrics() {
  [
    'metricProgram',
    'metricIk',
    'metricTravel',
    'metricCycle',
    'metricJointStep',
    'metricTcpError',
    'metricToolClearance'
  ]
    .forEach((id) => {
      byId(id).textContent = '--';
    });
}

function setCamera(view) {
  if (!cadViewer || !hasSolvedRobot()) {
    return;
  }
  cadViewer.setCamera(view);
}

function applySceneVisibility() {
  if (!cadViewer || !els.realRobotViewer.data) {
    return;
  }
  cadViewer.setVisibility({
    frames: els.showFrames.checked,
    path: els.showToolpath.checked,
    stock: els.showStock.checked
  });
}

function markProgramDirty(message = 'Program changed. Press Compute to update IK and simulation.') {
  state.programRevision += 1;
  state.collisionReport = null;
  state.dirty = true;
  pausePlayback();
  setRobotStatus(message, 'warning');
}

function addHomeToPathSummary() {
  if (!els.pathSummary.textContent.includes('Home start/end')) {
    els.pathSummary.textContent += ' | Home start/end';
  }
}

function resetSimulation() {
  state.programRevision += 1;
  const preset = defaults[state.unitMode];
  els.pathType.value = state.mode === 'welding' ? 'seam_line' : 'carving_3d';
  els.pathPoints.value = 90;
  els.pathPasses.value = 8;
  els.pathWidth.value = preset.pathWidth;
  els.weldingClearance.value = preset.weldingClearance;
  els.weldingStandoff.value = preset.weldingStandoff;
  setInputValues(startPoseInputs, preset.startPose);
  setInputValues(endPoseInputs, preset.endPose);
  setInputValues(workpiecePoseInputs, preset.workpiecePose);
  setInputValues(tcpPoseInputs, state.mode === 'welding' ? preset.weldingTcp : preset.machiningTcp);
  setInputValues(homeJointInputs, DEFAULT_HOME_JOINTS_DEG);
  setInputValues(stockSizeInputs, preset.stockSize);
  state.robotFrames = [];
  state.playbackFrames = [];
  state.homeJointsDeg = null;
  state.figureFrameCount = 0;
  state.playIndex = 0;
  state.workpieceFrame = null;
  state.tcpFromFlange = null;
  state.selectedWeldEdgeId = null;
  state.reverseWeldEdge = false;
  state.weldEdgeSelectionActive = false;
  state.collisionReport = null;
  state.dirty = true;
  stopPlayback(false);
  configureTimeline();
  resetMetrics();
  setJointValues([]);
  els.programBody.replaceChildren();
  byId('frameOriginsBody').replaceChildren();
  clearRobotFigure();
  setWeldEdgeSelection(false);
  state.program = [];
  els.pathSummary.textContent = 'Press Compute to generate the path.';
  setRobotStatus(`Default ${state.mode} program loaded. Press Compute Robot Program.`, 'warning');
  logMessage(`Simulation inputs reset to the default ${state.mode} operation.`);
}

function setRobotStatus(message, type) {
  els.robotStatus.className = 'robot-status';
  els.robotStatusDot.className = 'status-dot';
  if (type === 'warning') {
    els.robotStatus.classList.add('warning');
    els.robotStatusDot.classList.add('warning');
  } else if (type === 'error') {
    els.robotStatus.classList.add('error');
    els.robotStatusDot.classList.add('error');
  } else if (type === 'ready') {
    els.robotStatusDot.classList.add('ready');
  }
  byId('robotStatusText').textContent = message;
}

function setComputeLoading(loading) {
  const actionControls = [
    els.operationMode,
    els.uploadWorkpiece,
    els.selectWeldEdge,
    els.viewportSelectWeldEdge,
    els.clearWeldEdge,
    byId('resetSimulation'),
    byId('resetCalculator'),
    byId('resetWelding'),
    els.playPath,
    byId('firstFrame'),
    byId('previousFrame'),
    byId('nextFrame'),
    byId('lastFrame'),
    byId('exportCsv'),
    byId('exportJson'),
    ...document.querySelectorAll('[data-unit-mode]')
  ];
  const lockedControls = [
    ...document.querySelectorAll('input, select'),
    ...actionControls
  ];
  if (loading) {
    setWeldEdgeSelection(false);
    els.timeline.disabled = true;
    computeLockedControlStates = new Map(
      lockedControls
        .filter((control) => control !== els.timeline)
        .map((control) => [control, control.disabled])
    );
    computeLockedControlStates.forEach((_wasDisabled, control) => {
      control.disabled = true;
    });
  } else if (computeLockedControlStates) {
    computeLockedControlStates.forEach((wasDisabled, control) => {
      control.disabled = wasDisabled;
    });
    computeLockedControlStates = null;
    els.timeline.disabled = state.figureFrameCount === 0 || state.dirty;
  }
  els.computeRobot.disabled = state.uploadInFlight;
  els.computeRobot.classList.toggle('is-loading', loading);
  els.computeRobot.classList.toggle('cancel-compute', loading);
  els.computeRobot.setAttribute('aria-label', loading
    ? 'Stop the active robot program computation'
    : `Compute ${state.mode} robot program`);
  byId('computeText').textContent = loading
    ? 'Stop Compute'
    : `Compute ${state.mode === 'welding' ? 'Welding' : 'Machining'} Program`;
  byId('stopPath').textContent = loading ? 'Stop Compute' : 'Stop';
  byId('stopPath').classList.toggle('danger', loading);
  byId('stopPath').setAttribute('aria-label', loading
    ? 'Stop the active robot program computation'
    : 'Stop playback and return to the first frame');
  els.realRobotViewer.setAttribute('aria-busy', String(loading));
  if (cadViewer?.transformControls) {
    cadViewer.transformControls.enabled = !loading;
  }
  if (!loading) {
    updateWeldEdgeUi();
  }
}

function logMessage(message, type = 'info') {
  state.messages.unshift({
    message,
    type,
    time: new Date().toLocaleTimeString([], {hour: '2-digit', minute: '2-digit', second: '2-digit'})
  });
  state.messages = state.messages.slice(0, 80);
  renderMessages();
}

function renderMessages() {
  const fragment = document.createDocumentFragment();
  state.messages.forEach((entry) => {
    const item = document.createElement('li');
    item.className = entry.type;
    const time = document.createElement('span');
    time.className = 'message-time';
    time.textContent = entry.time;
    item.append(time, document.createTextNode(entry.message));
    fragment.appendChild(item);
  });
  els.messageList.replaceChildren(fragment);
}

function switchTab(tabName) {
  document.querySelectorAll('[data-tab]').forEach((button) => {
    button.classList.toggle('active', button.dataset.tab === tabName);
  });
  document.querySelectorAll('.tab-panel').forEach((panel) => {
    panel.classList.toggle('active', panel.id === `${tabName}Tab`);
  });
}

function executableRobotFrames() {
  const startHome = state.playbackFrames.find((frame) => frame.phase === 'home_start') || null;
  let endHome = null;
  for (let index = state.playbackFrames.length - 1; index >= 0; index--) {
    if (state.playbackFrames[index].phase === 'home_end') {
      endHome = state.playbackFrames[index];
      break;
    }
  }
  const homeJoints = state.homeJointsDeg || readHomeJointValues() || [...DEFAULT_HOME_JOINTS_DEG];
  const homeFrame = (phase, source) => ({
    ...(source || {}),
    phase,
    process_active: false,
    process_frame_index: null,
    program_index: null,
    pose: source?.pose || namedFramePose(source, 'TCP') || ['', '', '', '', '', ''],
    q_deg: source?.q_deg || [...homeJoints]
  });
  return [
    homeFrame('home_start', startHome),
    ...state.robotFrames.map((frame, index) => ({
      ...frame,
      phase: 'process',
      process_active: true,
      process_frame_index: index
    })),
    homeFrame('home_end', endHome)
  ];
}

function exportProgramPoint(frame) {
  if (frame.phase === 'home_start') {
    return 'HOME START';
  }
  if (frame.phase === 'home_end') {
    return 'HOME END';
  }
  return frame.program_index;
}

function exportCsv() {
  if (!state.robotFrames.length || state.dirty) {
    setRobotStatus('Press Compute before exporting the current program.', 'warning');
    return;
  }
  const header = ['MotionPhase', 'ProgramPoint', ...poseAxes, 'J1', 'J2', 'J3', 'J4', 'J5', 'J6'];
  const rows = executableRobotFrames().map((frame) => [
    frame.phase,
    exportProgramPoint(frame),
    ...(frame.pose || []),
    ...(frame.q_deg || [])
  ]);
  const csv = [header, ...rows].map((row) => row.map(csvValue).join(',')).join('\r\n');
  downloadFile(`KR10_${state.mode}_program.csv`, csv, 'text/csv');
  logMessage('Robot program exported as CSV.');
}

function exportJson() {
  if (!state.program.length || !state.robotFrames.length || state.dirty) {
    setRobotStatus('Press Compute before exporting the current project.', 'warning');
    return;
  }
  const payload = {
    name: `KR10 ${state.mode} program`,
    units: state.unitMode,
    mode: state.mode,
    operation: els.pathType.value,
    process: state.mode === 'machining'
      ? {
          material: els.material.value,
          tool_type: els.toolType.value,
          tool_diameter: numericValue(els.toolDiameter),
          flutes: numericValue(els.flutes),
          cutting_speed: numericValue(els.cuttingSpeed),
          chip_load: numericValue(els.chipLoad),
          axial_depth: numericValue(els.axialDepth),
          radial_depth: numericValue(els.radialDepth),
          spindle_rpm: Number(String(els.rpm.textContent).replaceAll(',', '')),
          feed_rate: Number(els.feedRate.dataset.rawValue || 0),
          material_removal_rate: Number(String(els.mrr.textContent).replaceAll(',', ''))
        }
      : {
          process: els.weldingProcess.value,
          material: els.weldingMaterial.value,
          wire_diameter: numericValue(els.wireDiameter),
          voltage: numericValue(els.weldVoltage),
          current: numericValue(els.weldCurrent),
          travel_speed: numericValue(els.weldTravelSpeed),
          wire_feed_speed: numericValue(els.wireFeedSpeed),
          shielding_gas: els.shieldingGas.value,
          gas_flow: numericValue(els.gasFlow),
          torch_clearance: numericValue(els.weldingClearance),
          tcp_standoff: numericValue(els.weldingStandoff),
          weld_edge_id: state.selectedWeldEdgeId,
          reverse_weld_edge: state.reverseWeldEdge,
          arc_power_kw: Number(byId('arcPower').textContent),
          heat_input_kj_mm: Number(byId('heatInput').textContent),
          deposition_rate_kg_h: Number(byId('depositionRate').textContent)
        },
    workpiece: readStock(),
    tcp_from_flange: readValues(tcpPoseInputs),
    home_joints_deg: state.homeJointsDeg,
    program: state.program,
    solved_robot_frames: state.robotFrames,
    executable_robot_frames: executableRobotFrames(),
    playback_frames: state.playbackFrames,
    metrics: state.metrics,
    collision: state.collisionReport
  };
  downloadFile(`KR10_${state.mode}_project.json`, JSON.stringify(payload, null, 2), 'application/json');
  logMessage(`${state.mode === 'welding' ? 'Welding' : 'Machining'} project exported as JSON.`);
}

function downloadFile(filename, content, type) {
  const url = URL.createObjectURL(new Blob([content], {type}));
  const anchor = document.createElement('a');
  anchor.href = url;
  anchor.download = filename;
  document.body.appendChild(anchor);
  anchor.click();
  anchor.remove();
  URL.revokeObjectURL(url);
}

function csvValue(value) {
  if (value === null || value === undefined || value === '') {
    return '""';
  }
  return Number.isFinite(Number(value)) ? Number(value).toFixed(5) : `"${String(value).replaceAll('"', '""')}"`;
}

async function checkServer() {
  if (window.location.protocol === 'file:') {
    els.serverStatus.classList.remove('online');
    els.serverStatusText.textContent = 'Server offline';
    return;
  }
  try {
    const response = await fetch('/health', {cache: 'no-store'});
    const payload = await response.json();
    if (!response.ok || !payload.ok) {
      throw new Error('Health check failed');
    }
    els.serverStatus.classList.add('online');
    els.serverStatusText.textContent = 'Robot server online';
    logMessage(`${payload.robot} workcell server loaded.`);
  } catch (_error) {
    els.serverStatus.classList.remove('online');
    els.serverStatusText.textContent = 'Server offline';
    setRobotStatus('Robot server is offline. Start cnc_workstation/server.py.', 'error');
  }
}

function hasSolvedRobot() {
  return Boolean(
    cadViewer && els.realRobotViewer.data && state.figureFrameCount > 0 && !state.dirty
  );
}

function setInputValues(inputs, values) {
  inputs.forEach((input, index) => {
    input.value = values[index];
  });
}

function readValues(inputs) {
  const values = inputs.map(numericValue);
  return values.every(Number.isFinite) ? values : null;
}

function readHomeJointValues() {
  const values = homeJointInputs.map((input) => {
    const rawValue = input.value.trim();
    return rawValue === '' ? Number.NaN : Number(rawValue);
  });
  return values.every(Number.isFinite) ? values : null;
}

function readValidHomeJoints() {
  const values = readHomeJointValues();
  if (!values) {
    setRobotStatus('Home position must contain six valid joint angles.', 'error');
    return null;
  }
  const invalidIndex = values.findIndex((value, index) => {
    const [minimum, maximum] = HOME_JOINT_LIMITS_DEG[index];
    return value < minimum || value > maximum;
  });
  if (invalidIndex >= 0) {
    const [minimum, maximum] = HOME_JOINT_LIMITS_DEG[invalidIndex];
    setRobotStatus(
      `Home J${invalidIndex + 1} must be between ${minimum} and ${maximum} degrees.`,
      'error'
    );
    homeJointInputs[invalidIndex].focus();
    return null;
  }
  return values;
}

function numericValue(input) {
  return Number(input.value);
}

function lengthToMm(value) {
  return state.unitMode === 'metric' ? value : value * 25.4;
}

function formatLengthFromMm(value) {
  const displayValue = state.unitMode === 'metric' ? value : value / 25.4;
  return `${formatNumber(displayValue, state.unitMode === 'metric' ? 2 : 3)} ${state.unitMode === 'metric' ? 'mm' : 'in'}`;
}

function clampInteger(value, minimum, maximum) {
  return Math.min(maximum, Math.max(minimum, Math.round(Number.isFinite(value) ? value : minimum)));
}

function lerp(start, end, blend) {
  return start * (1 - blend) + end * blend;
}

function formatNumber(value, decimals) {
  return Number(value).toLocaleString(undefined, {
    maximumFractionDigits: decimals,
    minimumFractionDigits: decimals
  });
}

function formatDuration(seconds) {
  if (!Number.isFinite(seconds)) {
    return '--';
  }
  if (seconds < 60) {
    return `${formatNumber(seconds, 1)} s`;
  }
  const minutes = Math.floor(seconds / 60);
  const remaining = Math.round(seconds % 60);
  return `${minutes}m ${remaining}s`;
}

document.querySelectorAll('[data-unit-mode]').forEach((button) => {
  button.addEventListener('click', () => setUnitMode(button.dataset.unitMode));
});

document.querySelectorAll('[data-tab]').forEach((button) => {
  button.addEventListener('click', () => switchTab(button.dataset.tab));
});

document.querySelectorAll('[data-camera]').forEach((button) => {
  button.addEventListener('click', () => setCamera(button.dataset.camera));
});

document.querySelectorAll('[data-transform-mode]').forEach((button) => {
  button.addEventListener('click', () => {
    document.querySelectorAll('[data-transform-mode]').forEach((candidate) => {
      candidate.classList.toggle('active', candidate === button);
    });
    cadViewer?.setTransformMode(button.dataset.transformMode);
  });
});

els.editTarget.addEventListener('change', () => {
  cadViewer?.selectTarget(els.editTarget.value, false);
  refreshTransformReadout();
});
els.transformSpace.addEventListener('change', applyCadTransformSettings);
els.transformSnap.addEventListener('change', applyCadTransformSettings);

els.operationMode.addEventListener('change', () => setOperationMode(els.operationMode.value));
els.selectWeldEdge.addEventListener('click', () => {
  setWeldEdgeSelection(!state.weldEdgeSelectionActive);
});
els.viewportSelectWeldEdge.addEventListener('click', () => {
  setWeldEdgeSelection(!state.weldEdgeSelectionActive);
});
els.clearWeldEdge.addEventListener('click', clearSelectedWeldEdge);
els.weldEdgeList.addEventListener('change', () => {
  if (els.weldEdgeList.value) {
    handleWeldEdgeSelection(els.weldEdgeList.value);
  } else {
    clearSelectedWeldEdge();
  }
});
els.reverseWeldEdge.addEventListener('change', () => {
  state.reverseWeldEdge = Boolean(els.reverseWeldEdge.checked && selectedWeldEdge());
  updateWeldEdgeUi();
  markProgramDirty('Weld direction changed. Compute the welding program again.');
});
els.pathType.addEventListener('change', () => {
  if (els.pathType.value !== 'seam_edge') {
    setWeldEdgeSelection(false);
  } else if (!selectedWeldEdge()) {
    setRobotStatus('Click Zoom & Pick Edge above the 3D view, then choose a cyan edge.', 'warning');
  }
});
els.material.addEventListener('change', applyMaterialPreset);
byId('calculate').addEventListener('click', calculate);
byId('resetCalculator').addEventListener('click', () => {
  resetCalculator();
  markProgramDirty('Machining inputs reset. Press Compute to update the program.');
});
byId('calculateWelding').addEventListener('click', calculateWelding);
byId('resetWelding').addEventListener('click', () => {
  resetWeldingInputs();
  markProgramDirty('Welding inputs reset. Press Compute to update the program.');
});
els.uploadWorkpiece.addEventListener('click', uploadWorkpiece);
els.workpieceFile.addEventListener('change', () => {
  if (els.workpieceFile.files.length) {
    void uploadWorkpiece();
  }
});
els.computeRobot.addEventListener('click', () => {
  if (state.computeInFlight) {
    void cancelActiveCompute();
    return;
  }
  void computeRobotProgram();
});
byId('resetSimulation').addEventListener('click', resetSimulation);
els.playPath.addEventListener('click', togglePlayback);
byId('firstFrame').addEventListener('click', () => {
  pausePlayback();
  void goToFrame(0);
});
byId('previousFrame').addEventListener('click', () => stepPlayback(-1));
byId('nextFrame').addEventListener('click', () => stepPlayback(1));
byId('lastFrame').addEventListener('click', () => {
  pausePlayback();
  void goToFrame(state.figureFrameCount - 1);
});
byId('stopPath').addEventListener('click', () => {
  if (state.computeInFlight) {
    void cancelActiveCompute();
    return;
  }
  stopPlayback(true);
});
els.timeline.addEventListener('input', () => {
  pausePlayback();
  void goToFrame(Number(els.timeline.value));
});
byId('exportCsv').addEventListener('click', exportCsv);
byId('exportJson').addEventListener('click', exportJson);
byId('clearMessages').addEventListener('click', () => {
  state.messages = [];
  renderMessages();
});

[els.showFrames, els.showToolpath, els.showStock].forEach((checkbox) => {
  checkbox.addEventListener('change', () => {
    if (checkbox === els.showStock) {
      markProgramDirty('Stock visibility changed. Compute to rebuild the complete scene.');
    }
    applySceneVisibility();
  });
});

[els.toolDiameter, els.flutes, els.cuttingSpeed, els.chipLoad, els.axialDepth, els.radialDepth]
  .forEach((input) => input.addEventListener('input', calculate));

[
  els.weldingProcess,
  els.weldingMaterial,
  els.wireDiameter,
  els.wireFeedSpeed,
  els.weldTravelSpeed,
  els.weldVoltage,
  els.weldCurrent
].forEach((input) => {
  input.addEventListener('input', calculateWelding);
  input.addEventListener('change', calculateWelding);
});

[
  {inputs: workpiecePoseInputs, label: 'Workpiece pose'},
  {inputs: tcpPoseInputs, label: 'TCP pose'}
].forEach(({inputs, label}) => {
  const target = inputs === tcpPoseInputs ? 'tcp' : 'workpiece';
  inputs.forEach((input) => {
    input.addEventListener('input', () => {
      previewCadPoseFromInputs(target);
      markProgramDirty(`${label} changed. Press Compute to generate the path and update IK.`);
    });
    input.addEventListener('change', () => {
      previewCadPoseFromInputs(target);
      markProgramDirty(`${label} changed. Press Compute to generate the path and update IK.`);
    });
  });
});

simulationInputs.forEach((input) => {
  const dirtyMessage = homeJointInputs.includes(input)
    ? 'Home position changed. Press Compute to update the complete robot motion.'
    : undefined;
  input.addEventListener('input', () => markProgramDirty(dirtyMessage));
  input.addEventListener('change', () => markProgramDirty(dirtyMessage));
});

window.addEventListener('resize', () => {
  cadViewer?.resize();
});

setOperationMode('machining', false);
setUnitMode('metric');
configureTimeline();
resetMetrics();
setJointValues([]);
logMessage('Workstation loaded. Edit the operation and press Compute Robot Program.');
void checkServer();
