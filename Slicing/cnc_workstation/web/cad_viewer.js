import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {TransformControls} from 'three/addons/controls/TransformControls.js';

const TOOL_TRACE_NAMES = new Set(['machining_tool', 'fronius_mtb500i']);
const EPSILON = 1e-9;

function traceValues(value) {
  if (Array.isArray(value) || ArrayBuffer.isView(value)) {
    return value;
  }
  if (!value || typeof value.bdata !== 'string') {
    return [];
  }
  const binary = window.atob(value.bdata);
  const bytes = new Uint8Array(binary.length);
  for (let index = 0; index < binary.length; index += 1) {
    bytes[index] = binary.charCodeAt(index);
  }
  const view = new DataView(bytes.buffer);
  const dtype = String(value.dtype || 'f8').toLowerCase().replace('<', '').replace('>', '');
  const readers = {
    f8: [8, (offset) => view.getFloat64(offset, true)],
    f4: [4, (offset) => view.getFloat32(offset, true)],
    i1: [1, (offset) => view.getInt8(offset)],
    i2: [2, (offset) => view.getInt16(offset, true)],
    i4: [4, (offset) => view.getInt32(offset, true)],
    u1: [1, (offset) => view.getUint8(offset)],
    u2: [2, (offset) => view.getUint16(offset, true)],
    u4: [4, (offset) => view.getUint32(offset, true)]
  };
  const [stride, read] = readers[dtype] || readers.f8;
  const result = new Array(Math.floor(bytes.byteLength / stride));
  for (let index = 0; index < result.length; index += 1) {
    result[index] = read(index * stride);
  }
  return result;
}

function finitePoint(x, y, z) {
  return Number.isFinite(Number(x)) && Number.isFinite(Number(y)) && Number.isFinite(Number(z));
}

function traceColor(value, fallback) {
  const candidate = Array.isArray(value) ? value[0] : value;
  try {
    return new THREE.Color(candidate || fallback);
  } catch (_error) {
    return new THREE.Color(fallback);
  }
}

function traceOpacity(trace) {
  const opacity = Number(trace.opacity ?? trace.marker?.opacity ?? trace.line?.opacity ?? 1);
  return Number.isFinite(opacity) ? THREE.MathUtils.clamp(opacity, 0, 1) : 1;
}

function matrixFromPose(pose, unitMode = 'metric') {
  const values = Array.isArray(pose) ? pose.map(Number) : [];
  if (values.length !== 6 || !values.every(Number.isFinite)) {
    return new THREE.Matrix4();
  }
  const factor = unitMode === 'imperial' ? 25.4 : 1;
  const [a, b, c] = values.slice(3).map(THREE.MathUtils.degToRad);
  const ca = Math.cos(a);
  const sa = Math.sin(a);
  const cb = Math.cos(b);
  const sb = Math.sin(b);
  const cc = Math.cos(c);
  const sc = Math.sin(c);
  return new THREE.Matrix4().set(
    ca * cb,
    ca * sb * sc - sa * cc,
    ca * sb * cc + sa * sc,
    values[0] * factor,
    sa * cb,
    sa * sb * sc + ca * cc,
    sa * sb * cc - ca * sc,
    values[1] * factor,
    -sb,
    cb * sc,
    cb * cc,
    values[2] * factor,
    0,
    0,
    0,
    1
  );
}

function poseFromMatrix(matrix, unitMode = 'metric') {
  const elements = matrix.elements;
  const rotation = [
    [elements[0], elements[4], elements[8]],
    [elements[1], elements[5], elements[9]],
    [elements[2], elements[6], elements[10]]
  ];
  const b = Math.asin(THREE.MathUtils.clamp(-rotation[2][0], -1, 1));
  const cosineB = Math.cos(b);
  let a;
  let c;
  if (Math.abs(cosineB) > EPSILON) {
    a = Math.atan2(rotation[1][0], rotation[0][0]);
    c = Math.atan2(rotation[2][1], rotation[2][2]);
  } else {
    a = Math.atan2(-rotation[0][1], rotation[1][1]);
    c = 0;
  }
  const factor = unitMode === 'imperial' ? 1 / 25.4 : 1;
  return [
    elements[12] * factor,
    elements[13] * factor,
    elements[14] * factor,
    THREE.MathUtils.radToDeg(a),
    THREE.MathUtils.radToDeg(b),
    THREE.MathUtils.radToDeg(c)
  ];
}

function traceCategories(name) {
  return {
    frames: /(^| )([XYZ])$/.test(name),
    path:
      name === 'Surface path' ||
      name === 'Current path point' ||
      name.includes('Path point') ||
      name.includes('Target') ||
      /^Path frame \d+ [XYZ]$/.test(name),
    stock: name.startsWith('Stock') || name.startsWith('Workpiece')
  };
}

function disposeMaterial(material) {
  if (Array.isArray(material)) {
    material.forEach(disposeMaterial);
  } else if (material) {
    material.dispose();
  }
}

function disposeChildren(group) {
  while (group.children.length) {
    const child = group.children[group.children.length - 1];
    group.remove(child);
    child.traverse((object) => {
      object.geometry?.dispose();
      disposeMaterial(object.material);
    });
  }
}

function scatterSegments(trace) {
  const segments = [];
  let active = [];
  const xValues = traceValues(trace.x);
  const yValues = traceValues(trace.y);
  const zValues = traceValues(trace.z);
  const length = Math.max(xValues.length, yValues.length, zValues.length);
  for (let index = 0; index < length; index += 1) {
    if (finitePoint(xValues[index], yValues[index], zValues[index])) {
      active.push(new THREE.Vector3(Number(xValues[index]), Number(yValues[index]), Number(zValues[index])));
    } else if (active.length) {
      segments.push(active);
      active = [];
    }
  }
  if (active.length) {
    segments.push(active);
  }
  return segments;
}

function markerPoints(trace) {
  const points = [];
  const sizes = traceValues(trace.marker?.size);
  const uniformSize = Number(trace.marker?.size ?? 5);
  const xValues = traceValues(trace.x);
  const yValues = traceValues(trace.y);
  const zValues = traceValues(trace.z);
  const length = Math.max(xValues.length, yValues.length, zValues.length);
  for (let index = 0; index < length; index += 1) {
    const size = sizes.length ? Number(sizes[index] ?? 0) : uniformSize;
    if (size > 0 && finitePoint(xValues[index], yValues[index], zValues[index])) {
      points.push(new THREE.Vector3(Number(xValues[index]), Number(yValues[index]), Number(zValues[index])));
    }
  }
  return points;
}

class CadWorkcellViewer {
  constructor(container, callbacks = {}) {
    this.container = container;
    this.callbacks = callbacks;
    this.figure = null;
    this.baseTraces = [];
    this.frames = [];
    this.traceObjects = [];
    this.selectedTarget = 'workpiece';
    this.unitMode = 'metric';
    this.flangeMatrix = new THREE.Matrix4();
    this.editRoots = {workpiece: null, tcp: null};
    this.visibility = {frames: true, path: true, stock: true};
    this.weldEdges = [];
    this.weldEdgeObjects = [];
    this.weldEdgeGroup = null;
    this.selectedWeldEdgeId = null;
    this.hoveredWeldEdgeId = null;
    this.weldEdgeSelectionEnabled = false;
    this.weldEdgesVisible = true;
    this.weldEdgeModelDiagonal = 100;
    this.weldEdgeDepthTolerance = 0.1;
    this.pointerStart = null;
    this.gizmoGesture = false;
    this.hasFitCamera = false;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color('#f4f7f8');
    this.camera = new THREE.PerspectiveCamera(42, 1, 0.1, 30000);
    this.camera.up.set(0, 0, 1);

    this.renderer = new THREE.WebGLRenderer({antialias: true, powerPreference: 'high-performance'});
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.08;
    this.renderer.domElement.className = 'cad-canvas';

    this.emptyState = document.createElement('div');
    this.emptyState.className = 'viewer-placeholder cad-empty-state';
    this.emptyState.textContent = 'The KUKA robot cell will appear here after IK is computed.';
    this.weldEdgeHint = document.createElement('div');
    this.weldEdgeHint.className = 'weld-edge-viewer-hint';
    this.weldEdgeHint.setAttribute('role', 'status');
    this.weldEdgeHint.textContent = 'Edge picking is active — click a bright cyan edge or curve.';
    this.weldEdgeHint.hidden = true;
    this.container.replaceChildren(
      this.renderer.domElement,
      this.emptyState,
      this.weldEdgeHint
    );

    this.content = new THREE.Group();
    this.content.name = 'workcell-content';
    this.scene.add(this.content);
    this.addEnvironment();

    this.orbitControls = new OrbitControls(this.camera, this.renderer.domElement);
    this.orbitControls.enableDamping = false;
    this.orbitControls.enableZoom = true;
    this.orbitControls.zoomToCursor = true;
    this.orbitControls.screenSpacePanning = true;
    this.orbitControls.minDistance = 30;
    this.orbitControls.maxDistance = 15000;
    this.orbitControls.addEventListener('change', () => this.render());

    this.transformControls = new TransformControls(this.camera, this.renderer.domElement);
    this.transformControls.setMode('translate');
    this.transformControls.setSpace('world');
    this.transformControls.setSize(0.82);
    this.scene.add(this.transformControls.getHelper());
    this.transformControls.addEventListener('change', () => this.render());
    this.transformControls.addEventListener('mouseDown', () => this.beginTransform());
    this.transformControls.addEventListener('objectChange', () => this.changeTransform());
    this.transformControls.addEventListener('mouseUp', () => this.commitTransform());

    this.raycaster = new THREE.Raycaster();
    this.pointer = new THREE.Vector2();
    this.renderer.domElement.addEventListener('pointerdown', (event) => {
      this.pointerStart = [event.clientX, event.clientY];
    });
    this.renderer.domElement.addEventListener('pointermove', (event) => this.hoverWeldEdge(event));
    this.renderer.domElement.addEventListener('pointerleave', () => this.setHoveredWeldEdge(null));
    this.renderer.domElement.addEventListener('pointerup', (event) => this.pickEditableObject(event));

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(this.container);
    this.resize();
    this.setCamera('iso');
  }

  addEnvironment() {
    const hemisphere = new THREE.HemisphereLight('#ffffff', '#67757b', 1.55);
    this.scene.add(hemisphere);
    const key = new THREE.DirectionalLight('#ffffff', 2.2);
    key.position.set(-600, -900, 1500);
    this.scene.add(key);
    const fill = new THREE.DirectionalLight('#b9d8e4', 1.05);
    fill.position.set(1200, 700, 800);
    this.scene.add(fill);

    const grid = new THREE.GridHelper(2400, 48, '#8f9da3', '#d4dde0');
    grid.rotation.x = Math.PI / 2;
    grid.position.set(450, 0, -18.5);
    grid.material.transparent = true;
    grid.material.opacity = 0.55;
    grid.userData.excludeFromFit = true;
    grid.raycast = () => {};
    this.scene.add(grid);
  }

  setFigure(figure, context = {}) {
    if (!figure || !Array.isArray(figure.data)) {
      throw new Error('The CAD viewer received an invalid robot figure.');
    }
    const preserveCamera = Boolean(this.figure);
    const cameraPosition = this.camera.position.clone();
    const cameraTarget = this.orbitControls.target.clone();
    const selectedTarget = this.selectedTarget;

    this.clearContent();
    this.figure = figure;
    this.baseTraces = figure.data;
    this.frames = Array.isArray(figure.frames) ? figure.frames : [];
    this.container.data = this.baseTraces;
    this.container.frames = this.frames;
    this.unitMode = context.unitMode || this.unitMode;
    this.flangeMatrix = matrixFromPose(context.flangeWorldPose, this.unitMode);

    this.baseTraces.forEach((trace, index) => {
      const traceObject = this.createTraceObject(trace, index);
      this.traceObjects[index] = traceObject;
      this.content.add(traceObject);
    });

    const workpieceMatrix = matrixFromPose(context.workpieceWorldPose, this.unitMode);
    const tcpMatrix = matrixFromPose(context.tcpWorldPose, this.unitMode);
    const workpieceLocalCoordinates = Boolean(
      figure.workpieceLocalCoordinates || context.workpieceLocalCoordinates
    );
    this.createEditRoot(
      'workpiece',
      this.workpieceTraceIndices(),
      workpieceMatrix,
      workpieceLocalCoordinates
    );
    this.createEditRoot('tcp', this.tcpTraceIndices(), tcpMatrix);
    this.setVisibility(this.visibility);
    this.emptyState.hidden = true;
    this.selectedTarget = selectedTarget;
    this.selectTarget(selectedTarget, false);

    if (preserveCamera) {
      this.camera.position.copy(cameraPosition);
      this.orbitControls.target.copy(cameraTarget);
      this.orbitControls.update();
    } else {
      this.fitCamera('iso');
    }
    this.render();
  }

  clearContent() {
    this.transformControls.detach();
    disposeChildren(this.content);
    this.traceObjects = [];
    this.editRoots = {workpiece: null, tcp: null};
    this.weldEdgeObjects = [];
    this.weldEdgeGroup = null;
    this.hoveredWeldEdgeId = null;
    this.weldEdgeModelDiagonal = 100;
  }

  clear() {
    this.clearContent();
    this.figure = null;
    this.baseTraces = [];
    this.frames = [];
    this.container.data = null;
    this.container.frames = null;
    this.emptyState.hidden = false;
    this.render();
  }

  createTraceObject(trace, index) {
    const group = new THREE.Group();
    const name = String(trace.name || `Trace ${index}`);
    group.name = name;
    group.visible = trace.visible !== false && trace.visible !== 'legendonly';
    group.userData.traceIndex = index;
    group.userData.traceName = name;
    group.userData.categories = traceCategories(name);
    group.userData.baseTrace = trace;
    this.buildTraceContent(group, trace);
    return group;
  }

  buildTraceContent(group, trace) {
    if (trace.type === 'mesh3d') {
      this.buildMeshTrace(group, trace);
    } else if (trace.type === 'scatter3d') {
      this.buildScatterTrace(group, trace);
    }
  }

  buildMeshTrace(group, trace) {
    const xValues = traceValues(trace.x);
    const yValues = traceValues(trace.y);
    const zValues = traceValues(trace.z);
    const positions = [];
    const count = Math.min(xValues.length, yValues.length, zValues.length);
    for (let index = 0; index < count; index += 1) {
      positions.push(Number(xValues[index]), Number(yValues[index]), Number(zValues[index]));
    }
    if (!positions.length) {
      return;
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    const iValues = traceValues(trace.i);
    const jValues = traceValues(trace.j);
    const kValues = traceValues(trace.k);
    if (iValues.length && jValues.length && kValues.length) {
      const indices = [];
      const faceCount = Math.min(iValues.length, jValues.length, kValues.length);
      for (let index = 0; index < faceCount; index += 1) {
        indices.push(Number(iValues[index]), Number(jValues[index]), Number(kValues[index]));
      }
      geometry.setIndex(indices);
    }
    geometry.computeVertexNormals();
    geometry.computeBoundingSphere();
    const opacity = traceOpacity(trace);
    const material = new THREE.MeshStandardMaterial({
      color: traceColor(trace.color, '#9aa5aa'),
      roughness: 0.66,
      metalness: 0.05,
      flatShading: Boolean(trace.flatshading),
      side: THREE.DoubleSide,
      transparent: opacity < 0.999,
      opacity,
      depthWrite: opacity > 0.75
    });
    const mesh = new THREE.Mesh(geometry, material);
    mesh.name = group.name;
    mesh.userData.traceIndex = group.userData.traceIndex;
    group.userData.mesh = mesh;
    group.add(mesh);
  }

  buildScatterTrace(group, trace) {
    const mode = String(trace.mode || 'markers');
    if (mode.includes('lines')) {
      const material = new THREE.LineBasicMaterial({
        color: traceColor(trace.line?.color, '#52646c'),
        transparent: traceOpacity(trace) < 0.999,
        opacity: traceOpacity(trace),
        depthTest: true
      });
      scatterSegments(trace).forEach((points) => {
        if (points.length < 2) {
          return;
        }
        const geometry = new THREE.BufferGeometry().setFromPoints(points);
        const line = new THREE.Line(geometry, material.clone());
        line.name = group.name;
        group.add(line);
      });
      material.dispose();
    }
    if (mode.includes('markers')) {
      const points = markerPoints(trace);
      if (points.length) {
        const markerSizes = traceValues(trace.marker?.size);
        const sizeValue = markerSizes.length
          ? Math.max(...markerSizes.map(Number).filter(Number.isFinite), 3)
          : Number(trace.marker?.size || 5);
        const geometry = new THREE.BufferGeometry().setFromPoints(points);
        const material = new THREE.PointsMaterial({
          color: traceColor(trace.marker?.color, trace.line?.color || '#f4bf31'),
          size: THREE.MathUtils.clamp(sizeValue * 1.35, 4, 13),
          sizeAttenuation: false,
          transparent: traceOpacity(trace) < 0.999,
          opacity: traceOpacity(trace)
        });
        const markers = new THREE.Points(geometry, material);
        markers.name = group.name;
        group.add(markers);
      }
    }
  }

  updateTraceObject(index, patch) {
    const group = this.traceObjects[index];
    const baseTrace = this.baseTraces[index];
    if (!group || !baseTrace || !patch) {
      return;
    }
    const trace = {
      ...baseTrace,
      ...patch,
      line: {...(baseTrace.line || {}), ...(patch.line || {})},
      marker: {...(baseTrace.marker || {}), ...(patch.marker || {})}
    };
    if (trace.type === 'mesh3d' && group.userData.mesh) {
      const mesh = group.userData.mesh;
      const position = mesh.geometry.getAttribute('position');
      const xValues = traceValues(trace.x);
      const yValues = traceValues(trace.y);
      const zValues = traceValues(trace.z);
      const count = Math.min(xValues.length, yValues.length, zValues.length);
      if (position && position.count === count) {
        for (let vertex = 0; vertex < count; vertex += 1) {
          position.setXYZ(vertex, Number(xValues[vertex]), Number(yValues[vertex]), Number(zValues[vertex]));
        }
        position.needsUpdate = true;
        mesh.geometry.computeVertexNormals();
        mesh.geometry.computeBoundingSphere();
        return;
      }
    }
    disposeChildren(group);
    delete group.userData.mesh;
    this.buildTraceContent(group, trace);
    this.tagEditableDescendants(group, group.userData.editTarget);
  }

  setFrame(index, context = {}) {
    if (!this.figure || !this.frames.length) {
      return;
    }
    const frameIndex = THREE.MathUtils.clamp(Math.round(index), 0, this.frames.length - 1);
    const frame = this.frames[frameIndex];
    const traceIndices = frame.traces || [];
    (frame.data || []).forEach((patch, dataIndex) => {
      this.updateTraceObject(Number(traceIndices[dataIndex]), patch);
    });
    this.updateReferenceFrames(context, true);
    this.setVisibility(this.visibility);
    this.render();
  }

  workpieceTraceIndices() {
    const indices = [];
    this.baseTraces.forEach((trace, index) => {
      const name = String(trace.name || '');
      if (
        name.startsWith('Stock') ||
        name.startsWith('Workpiece') ||
        name === 'Surface path' ||
        /^Path frame \d+ [XYZ]$/.test(name)
      ) {
        indices.push(index);
      }
    });
    return indices;
  }

  tcpTraceIndices() {
    const indices = [];
    this.baseTraces.forEach((trace, index) => {
      const name = String(trace.name || '');
      if (TOOL_TRACE_NAMES.has(name) || /^TCP [XYZ]$/.test(name)) {
        indices.push(index);
      }
    });
    return indices;
  }

  createEditRoot(target, indices, worldMatrix, childrenAreLocal = false) {
    if (!indices.length) {
      return;
    }
    const root = new THREE.Group();
    root.name = `${target}-placement-root`;
    root.userData.editTarget = target;
    this.applyRootMatrix(root, worldMatrix);
    this.content.add(root);
    const childMatrix = childrenAreLocal
      ? new THREE.Matrix4()
      : worldMatrix.clone().invert();
    indices.forEach((index) => {
      const traceObject = this.traceObjects[index];
      if (!traceObject) {
        return;
      }
      root.add(traceObject);
      traceObject.matrixAutoUpdate = false;
      traceObject.matrix.copy(childMatrix);
      traceObject.userData.localToEditRoot = childrenAreLocal;
      traceObject.userData.editTarget = target;
      this.tagEditableDescendants(traceObject, target);
    });
    this.editRoots[target] = root;
  }

  tagEditableDescendants(object, target) {
    if (!target) {
      return;
    }
    object.traverse((child) => {
      child.userData.editTarget = target;
    });
  }

  applyRootMatrix(root, matrix) {
    matrix.decompose(root.position, root.quaternion, root.scale);
    root.updateMatrix();
    root.updateMatrixWorld(true);
  }

  rebaseRoot(target, worldMatrix) {
    const root = this.editRoots[target];
    if (!root || this.transformControls.dragging) {
      return;
    }
    this.applyRootMatrix(root, worldMatrix);
    const inverse = worldMatrix.clone().invert();
    root.children.forEach((child) => {
      child.matrixAutoUpdate = false;
      child.matrix.copy(child.userData.localToEditRoot ? new THREE.Matrix4() : inverse);
    });
    root.updateMatrixWorld(true);
  }

  updateReferenceFrames(context = {}, rebaseTcp = false) {
    this.unitMode = context.unitMode || this.unitMode;
    if (context.flangeWorldPose) {
      this.flangeMatrix = matrixFromPose(context.flangeWorldPose, this.unitMode);
    }
    if (rebaseTcp && context.tcpWorldPose) {
      this.rebaseRoot('tcp', matrixFromPose(context.tcpWorldPose, this.unitMode));
    }
  }

  previewPose(target, pose, context = {}) {
    const root = this.editRoots[target];
    if (!root || !Array.isArray(pose)) {
      return;
    }
    this.updateReferenceFrames(context, false);
    let worldMatrix = matrixFromPose(pose, this.unitMode);
    if (target === 'tcp') {
      worldMatrix = this.flangeMatrix.clone().multiply(worldMatrix);
    }
    this.applyRootMatrix(root, worldMatrix);
    this.render();
  }

  selectTarget(target, notify = true) {
    if (!['workpiece', 'tcp'].includes(target)) {
      return;
    }
    this.selectedTarget = target;
    const root = this.editRoots[target];
    if (root && !this.weldEdgeSelectionEnabled) {
      this.transformControls.attach(root);
    } else {
      this.transformControls.detach();
    }
    if (notify) {
      this.callbacks.onSelectionChange?.(target);
    }
    this.render();
  }

  setTransformMode(mode) {
    if (mode === 'translate' || mode === 'rotate') {
      this.transformControls.setMode(mode);
      this.render();
    }
  }

  setTransformSpace(space) {
    if (space === 'world' || space === 'local') {
      this.transformControls.setSpace(space);
      this.render();
    }
  }

  setSnap(translationMm, rotationDeg) {
    this.transformControls.setTranslationSnap(Number.isFinite(translationMm) ? translationMm : null);
    this.transformControls.setRotationSnap(
      Number.isFinite(rotationDeg) ? THREE.MathUtils.degToRad(rotationDeg) : null
    );
  }

  currentEditablePose() {
    const root = this.editRoots[this.selectedTarget];
    if (!root) {
      return null;
    }
    root.updateMatrixWorld(true);
    let matrix = root.matrixWorld.clone();
    if (this.selectedTarget === 'tcp') {
      matrix = this.flangeMatrix.clone().invert().multiply(matrix);
    }
    return poseFromMatrix(matrix, this.unitMode);
  }

  beginTransform() {
    this.gizmoGesture = true;
    this.orbitControls.enabled = false;
    this.callbacks.onTransform?.({
      target: this.selectedTarget,
      pose: this.currentEditablePose(),
      phase: 'start'
    });
  }

  changeTransform() {
    this.callbacks.onTransform?.({
      target: this.selectedTarget,
      pose: this.currentEditablePose(),
      phase: 'change'
    });
    this.render();
  }

  commitTransform() {
    this.orbitControls.enabled = true;
    this.callbacks.onTransform?.({
      target: this.selectedTarget,
      pose: this.currentEditablePose(),
      phase: 'commit'
    });
    window.setTimeout(() => {
      this.gizmoGesture = false;
    }, 0);
  }

  pickEditableObject(event) {
    if (!this.pointerStart || this.gizmoGesture || !this.figure) {
      return;
    }
    const movement = Math.hypot(event.clientX - this.pointerStart[0], event.clientY - this.pointerStart[1]);
    this.pointerStart = null;
    const movementTolerance = event.pointerType === 'touch' ? 12 : 8;
    if (movement > movementTolerance) {
      return;
    }
    if (!this.updatePointerFromEvent(event)) {
      return;
    }
    if (this.weldEdgeSelectionEnabled) {
      const weldEdgeId = this.pickWeldEdgeAtCurrentPointer();
      if (weldEdgeId) {
        this.setSelectedWeldEdge(weldEdgeId);
        this.callbacks.onWeldEdgeSelection?.(weldEdgeId);
      }
      return;
    }
    const pickable = [];
    Object.values(this.editRoots).forEach((root) => {
      root?.traverse((object) => {
        if (object.isMesh && object.visible && object.userData.editTarget) {
          pickable.push(object);
        }
      });
    });
    const hit = this.raycaster.intersectObjects(pickable, false)[0];
    if (hit?.object.userData.editTarget) {
      this.selectTarget(hit.object.userData.editTarget);
    }
  }

  setWeldEdges(edges = [], options = {}) {
    this.weldEdges = Array.isArray(edges) ? edges : [];
    if (Object.prototype.hasOwnProperty.call(options, 'selectedEdgeId')) {
      this.selectedWeldEdgeId = options.selectedEdgeId || null;
    }
    if (Object.prototype.hasOwnProperty.call(options, 'visible')) {
      this.weldEdgesVisible = Boolean(options.visible);
    }
    this.setWeldEdgeSelectionEnabled(Boolean(options.enabled), false);
    this.rebuildWeldEdgeOverlay();
  }

  rebuildWeldEdgeOverlay() {
    if (this.weldEdgeGroup) {
      this.weldEdgeGroup.parent?.remove(this.weldEdgeGroup);
      disposeChildren(this.weldEdgeGroup);
    }
    this.weldEdgeObjects = [];
    this.weldEdgeGroup = null;
    const root = this.editRoots.workpiece;
    if (!root || !this.weldEdges.length) {
      this.render();
      return;
    }

    const group = new THREE.Group();
    group.name = 'weld-edge-overlay';
    group.userData.localToEditRoot = true;
    group.matrixAutoUpdate = false;
    group.matrix.identity();
    const edgeBounds = new THREE.Box3();
    this.weldEdges.forEach((edge) => {
      const points = Array.isArray(edge.pointsMm)
        ? edge.pointsMm
            .filter((point) => Array.isArray(point) && point.length >= 3 && finitePoint(...point))
            .map((point) => new THREE.Vector3(Number(point[0]), Number(point[1]), Number(point[2])))
        : [];
      if (points.length < 2) {
        return;
      }
      points.forEach((point) => edgeBounds.expandByPoint(point));
      if (edge.closed && !points[0].equals(points[points.length - 1])) {
        points.push(points[0].clone());
      }
      const geometry = new THREE.BufferGeometry().setFromPoints(points);
      geometry.computeBoundingSphere();
      const material = new THREE.LineBasicMaterial({
        color: '#00e5ff',
        transparent: true,
        opacity: 1,
        depthTest: true,
        depthWrite: false
      });
      const line = new THREE.Line(geometry, material);
      line.name = String(edge.label || edge.id || 'Weld edge');
      line.renderOrder = 1000;
      line.userData.weldEdgeId = String(edge.id);
      line.userData.localToEditRoot = true;
      group.add(line);
      this.weldEdgeObjects.push(line);
    });
    root.add(group);
    this.weldEdgeGroup = group;
    this.weldEdgeModelDiagonal = edgeBounds.isEmpty()
      ? 100
      : Math.max(0.1, edgeBounds.getSize(new THREE.Vector3()).length());
    this.updateWeldEdgeAppearance();
    root.updateMatrixWorld(true);
    if (this.weldEdgeSelectionEnabled) {
      this.focusWeldEdges();
    }
    this.render();
  }

  setWeldEdgeSelectionEnabled(enabled, render = true) {
    this.weldEdgeSelectionEnabled = Boolean(enabled) && this.weldEdges.length > 0;
    this.renderer.domElement.classList.toggle(
      'edge-selection-active',
      this.weldEdgeSelectionEnabled
    );
    this.renderer.domElement.setAttribute(
      'aria-label',
      this.weldEdgeSelectionEnabled
        ? '3D workcell. Weld edge selection is active; click a highlighted edge.'
        : 'Interactive 3D robot workcell.'
    );
    this.weldEdgeHint.hidden = !this.weldEdgeSelectionEnabled;
    if (this.weldEdgeSelectionEnabled) {
      this.transformControls.detach();
      this.focusWeldEdges();
    } else {
      this.setHoveredWeldEdge(null, false);
      const root = this.editRoots[this.selectedTarget];
      if (root) {
        this.transformControls.attach(root);
      }
    }
    this.updateWeldEdgeAppearance();
    if (render) {
      this.render();
    }
  }

  setSelectedWeldEdge(edgeId) {
    this.selectedWeldEdgeId = edgeId || null;
    this.updateWeldEdgeAppearance();
    this.render();
  }

  setHoveredWeldEdge(edgeId, render = true) {
    if (this.hoveredWeldEdgeId === edgeId) {
      return;
    }
    this.hoveredWeldEdgeId = edgeId;
    this.updateWeldEdgeAppearance();
    if (render) {
      this.render();
    }
  }

  updateWeldEdgeAppearance() {
    this.weldEdgeObjects.forEach((line) => {
      const edgeId = line.userData.weldEdgeId;
      const selected = edgeId === this.selectedWeldEdgeId;
      const hovered = edgeId === this.hoveredWeldEdgeId;
      line.visible = this.weldEdgesVisible && (
        this.weldEdgeSelectionEnabled || selected
      );
      line.material.color.set(selected ? '#ff6b16' : hovered ? '#ffe04a' : '#00e5ff');
      line.material.opacity = 1;
    });
  }

  focusWeldEdges() {
    if (!this.weldEdgeGroup || !this.weldEdgeObjects.length) {
      return;
    }
    this.weldEdgeGroup.updateMatrixWorld(true);
    const bounds = new THREE.Box3();
    this.weldEdgeObjects.forEach((line) => bounds.expandByObject(line, true));
    if (bounds.isEmpty()) {
      return;
    }
    const center = bounds.getCenter(new THREE.Vector3());
    const size = bounds.getSize(new THREE.Vector3());
    const radius = Math.max(size.length() * 0.5, 5);
    let direction = this.camera.position.clone().sub(this.orbitControls.target);
    if (direction.lengthSq() < EPSILON) {
      direction.set(1.05, -1.25, 0.82);
    }
    direction.normalize();
    const halfFov = THREE.MathUtils.degToRad(this.camera.fov * 0.5);
    const distance = Math.max(
      this.orbitControls.minDistance,
      radius / Math.max(Math.sin(halfFov), 0.1) * 1.35
    );
    this.orbitControls.target.copy(center);
    this.camera.position.copy(center).add(direction.multiplyScalar(distance));
    this.camera.near = Math.max(0.05, distance / 5000);
    this.camera.far = Math.max(10000, distance * 30);
    this.camera.updateProjectionMatrix();
    this.orbitControls.update();
  }

  updatePointerFromEvent(event) {
    const rect = this.renderer.domElement.getBoundingClientRect();
    if (!rect.width || !rect.height) {
      return false;
    }
    this.pointer.x = (event.clientX - rect.left) / rect.width * 2 - 1;
    this.pointer.y = -(event.clientY - rect.top) / rect.height * 2 + 1;
    this.raycaster.setFromCamera(this.pointer, this.camera);
    const distance = Math.max(1, this.camera.position.distanceTo(this.orbitControls.target));
    const worldPerPixel = 2 * distance * Math.tan(THREE.MathUtils.degToRad(this.camera.fov * 0.5)) / rect.height;
    const diagonal = this.weldEdgeModelDiagonal;
    const minimumThreshold = Math.max(0.03, diagonal * 0.0005);
    this.raycaster.params.Line.threshold = Math.max(worldPerPixel * 12, minimumThreshold);
    this.weldEdgeDepthTolerance = Math.max(diagonal * 0.0001, worldPerPixel * 1.5);
    return true;
  }

  pickWeldEdgeAtCurrentPointer() {
    const visibleEdges = this.weldEdgeObjects.filter((line) => line.visible);
    const edgeHits = this.raycaster.intersectObjects(visibleEdges, false);
    if (!edgeHits.length) {
      return null;
    }
    const workpieceMeshes = [];
    this.editRoots.workpiece?.traverse((object) => {
      if (object.isMesh && object.visible && object.userData.editTarget === 'workpiece') {
        workpieceMeshes.push(object);
      }
    });
    const surfaceHit = this.raycaster.intersectObjects(workpieceMeshes, false)[0];
    const visibilityTolerance = this.weldEdgeDepthTolerance;
    const visibleHit = edgeHits.find((hit) => (
      !surfaceHit || hit.distance <= surfaceHit.distance + visibilityTolerance
    ));
    return visibleHit?.object.userData.weldEdgeId || null;
  }

  hoverWeldEdge(event) {
    if (!this.weldEdgeSelectionEnabled || event.buttons || !this.figure) {
      return;
    }
    if (!this.updatePointerFromEvent(event)) {
      return;
    }
    this.setHoveredWeldEdge(this.pickWeldEdgeAtCurrentPointer());
  }

  setVisibility(nextVisibility) {
    this.visibility = {...this.visibility, ...nextVisibility};
    this.traceObjects.forEach((object, index) => {
      if (!object) {
        return;
      }
      const baseVisible = this.baseTraces[index]?.visible !== false &&
        this.baseTraces[index]?.visible !== 'legendonly';
      const categories = object.userData.categories || {};
      const categoryVisible =
        (!categories.frames || this.visibility.frames) &&
        (!categories.path || this.visibility.path) &&
        (!categories.stock || this.visibility.stock);
      object.visible = baseVisible && categoryVisible;
    });
    this.render();
  }

  fitCamera(view = 'fit') {
    if (!this.figure) {
      return;
    }
    const box = new THREE.Box3();
    this.traceObjects.forEach((object) => {
      if (object && object.name !== 'Floor') {
        box.expandByObject(object, true);
      }
    });
    if (box.isEmpty()) {
      return;
    }
    const center = box.getCenter(new THREE.Vector3());
    const size = box.getSize(new THREE.Vector3());
    const radius = Math.max(size.length() * 0.5, 200);
    const distance = radius / Math.tan(THREE.MathUtils.degToRad(this.camera.fov * 0.5)) * 1.08;
    let direction;
    if (view === 'iso') {
      direction = new THREE.Vector3(1.05, -1.25, 0.82).normalize();
      this.camera.up.set(0, 0, 1);
    } else if (view === 'front') {
      direction = new THREE.Vector3(0, -1, 0.15).normalize();
      this.camera.up.set(0, 0, 1);
    } else if (view === 'top') {
      direction = new THREE.Vector3(0, 0, 1);
      this.camera.up.set(0, 1, 0);
    } else {
      direction = this.camera.position.clone().sub(this.orbitControls.target).normalize();
      if (direction.lengthSq() < EPSILON) {
        direction.set(1.05, -1.25, 0.82).normalize();
      }
    }
    this.orbitControls.target.copy(center);
    this.camera.position.copy(center).add(direction.multiplyScalar(distance));
    this.camera.near = Math.max(0.1, distance / 5000);
    this.camera.far = Math.max(10000, distance * 20);
    this.camera.updateProjectionMatrix();
    this.orbitControls.update();
    this.hasFitCamera = true;
    this.render();
  }

  setCamera(view) {
    if (this.figure) {
      this.fitCamera(view);
      return;
    }
    this.camera.position.set(1900, -1700, 1250);
    this.orbitControls.target.set(500, 0, 350);
    this.orbitControls.update();
    this.render();
  }

  resize() {
    const width = Math.max(1, this.container.clientWidth);
    const height = Math.max(1, this.container.clientHeight);
    this.renderer.setSize(width, height, false);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.render();
  }

  render() {
    this.renderer.render(this.scene, this.camera);
  }
}

window.CadWorkcellViewer = CadWorkcellViewer;
window.dispatchEvent(new CustomEvent('cad-workcell-viewer-ready'));
