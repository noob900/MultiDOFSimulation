// Visual and interaction audit for the local Three.js CAD viewport.
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import {spawn} from 'node:child_process';

const DEBUG_PORT = 9225;
const TARGET_URL = 'http://127.0.0.1:8770/';
const EDGE_PATH = process.env.EDGE_PATH ||
  'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe';

async function targetForBrowser() {
  for (let attempt = 0; attempt < 50; attempt += 1) {
    try {
      const targets = await (await fetch(`http://127.0.0.1:${DEBUG_PORT}/json/list`)).json();
      const target = targets.find((item) => item.type === 'page' && item.url.startsWith(TARGET_URL));
      if (target) {
        return target;
      }
    } catch (_error) {
      // Edge is still starting.
    }
    await new Promise((resolve) => setTimeout(resolve, 200));
  }
  throw new Error('CAD audit browser target was not found.');
}

async function connect(target) {
  const socket = new WebSocket(target.webSocketDebuggerUrl);
  await new Promise((resolve, reject) => {
    socket.onopen = resolve;
    socket.onerror = reject;
  });
  let nextId = 1;
  const pending = new Map();
  const diagnostics = {exceptions: [], console: []};
  socket.onmessage = (event) => {
    const message = JSON.parse(event.data);
    if (message.method === 'Runtime.exceptionThrown') {
      diagnostics.exceptions.push(message.params.exceptionDetails.text);
    }
    if (message.method === 'Runtime.consoleAPICalled' && message.params.type === 'error') {
      diagnostics.console.push(message.params.args.map((arg) => arg.value || arg.description).join(' '));
    }
    if (!message.id || !pending.has(message.id)) {
      return;
    }
    const handlers = pending.get(message.id);
    pending.delete(message.id);
    if (message.error) {
      handlers.reject(new Error(message.error.message));
    } else {
      handlers.resolve(message.result);
    }
  };
  return {
    socket,
    diagnostics,
    send(method, params = {}) {
      return new Promise((resolve, reject) => {
        const id = nextId++;
        pending.set(id, {resolve, reject});
        socket.send(JSON.stringify({id, method, params}));
      });
    }
  };
}

async function evaluate(send, expression, awaitPromise = false) {
  const result = await send('Runtime.evaluate', {
    expression,
    awaitPromise,
    returnByValue: true
  });
  if (result.exceptionDetails) {
    throw new Error(result.exceptionDetails.exception?.description || result.exceptionDetails.text);
  }
  return result.result?.value;
}

async function waitFor(send, expression, message, attempts = 240) {
  for (let attempt = 0; attempt < attempts; attempt += 1) {
    if (await evaluate(send, expression)) {
      return;
    }
    await new Promise((resolve) => setTimeout(resolve, 250));
  }
  throw new Error(message);
}

function assert(condition, message, details) {
  if (!condition) {
    throw new Error(`${message}: ${JSON.stringify(details)}`);
  }
}

async function main() {
  const profile = path.join(os.tmpdir(), `cnc-cad-audit-${process.pid}`);
  const edge = spawn(EDGE_PATH, [
    '--headless=new',
    '--disable-gpu',
    '--hide-scrollbars',
    '--window-size=1440,1100',
    `--remote-debugging-port=${DEBUG_PORT}`,
    `--user-data-dir=${profile}`,
    TARGET_URL
  ], {stdio: 'ignore'});

  try {
    const {socket, diagnostics, send} = await connect(await targetForBrowser());
    await send('Runtime.enable');
    await send('Page.enable');
    await waitFor(
      send,
      "typeof cadViewer !== 'undefined' && cadViewer !== null && " +
        "document.getElementById('serverStatus').classList.contains('online')",
      'CAD viewer did not initialize.'
    );
    await evaluate(
      send,
      "document.getElementById('pathPoints').value='8';" +
        "document.getElementById('pathPasses').value='2';" +
        "document.getElementById('homeJ6').value='200';" +
        "document.getElementById('homeJ6').dispatchEvent(new Event('input',{bubbles:true}));" +
        'computeRobotProgram()',
      true
    );

    const visual = JSON.parse(await evaluate(send, `(() => {
      cadViewer.render();
      const contentBox = (() => {
        const result = {min: [Infinity, Infinity, Infinity], max: [-Infinity, -Infinity, -Infinity]};
        cadViewer.content.traverse((object) => {
          if (!object.isMesh || !object.geometry?.attributes?.position) return;
          object.geometry.computeBoundingBox();
          const bounds = object.geometry.boundingBox.clone().applyMatrix4(object.matrixWorld);
          for (let axis = 0; axis < 3; axis += 1) {
            result.min[axis] = Math.min(result.min[axis], bounds.min.getComponent(axis));
            result.max[axis] = Math.max(result.max[axis], bounds.max.getComponent(axis));
          }
        });
        return result;
      })();
      const gl = cadViewer.renderer.getContext();
      const width = gl.drawingBufferWidth;
      const height = gl.drawingBufferHeight;
      const pixels = new Uint8Array(width * height * 4);
      gl.readPixels(0, 0, width, height, gl.RGBA, gl.UNSIGNED_BYTE, pixels);
      let coloredPixels = 0;
      let orangePixels = 0;
      for (let index = 0; index < pixels.length; index += 16) {
        const r = pixels[index];
        const g = pixels[index + 1];
        const b = pixels[index + 2];
        if (Math.max(r, g, b) - Math.min(r, g, b) > 18) coloredPixels += 1;
        if (r > 130 && r > g * 1.25 && g > b * 1.2) orangePixels += 1;
      }
      return JSON.stringify({
        canvas: [width, height],
        meshes: cadViewer.traceObjects.filter((object) => object?.userData.mesh).length,
        camera: cadViewer.camera.position.toArray(),
        target: cadViewer.orbitControls.target.toArray(),
        contentBox,
        coloredPixels,
        orangePixels,
        renderCalls: cadViewer.renderer.info.render.calls,
        triangles: cadViewer.renderer.info.render.triangles,
        workpieceRoot: cadViewer.editRoots.workpiece?.position.toArray(),
        tcpRoot: cadViewer.editRoots.tcp?.position.toArray(),
        homeJoints: state.homeJointsDeg,
        homeInput: readValues(homeJointInputs),
        processFrames: state.robotFrames.length,
        playbackFrames: state.playbackFrames.length,
        animationFrames: state.figureFrameCount,
        firstPlayback: state.playbackFrames[0],
        lastPlayback: state.playbackFrames.at(-1),
        initialJoint6Readout: Number(document.getElementById('joint6').textContent),
        programPoses: state.metrics?.program_poses,
        ikPoses: state.metrics?.ik_poses
      });
    })()`));

    assert(visual.canvas[0] > 500 && visual.canvas[1] >= 500, 'CAD canvas has invalid dimensions', visual);
    assert(visual.meshes >= 8 && visual.triangles > 1000, 'Robot meshes did not reach WebGL', visual);
    assert(visual.coloredPixels > 100 && visual.orangePixels > 20, 'Robot is not visibly framed in the canvas', visual);
    assert(
      JSON.stringify(visual.homeJoints) === JSON.stringify([0, -90, 90, 0, 0, 200]) &&
        JSON.stringify(visual.homeInput) === JSON.stringify(visual.homeJoints) &&
        visual.processFrames === 8 && visual.programPoses === 8 && visual.ikPoses === 8 &&
        visual.playbackFrames === visual.animationFrames && visual.playbackFrames > visual.processFrames &&
        visual.firstPlayback.phase === 'home_start' && visual.lastPlayback.phase === 'home_end' &&
        Math.abs(visual.firstPlayback.q_deg[5] - 200) < 0.001 &&
        Math.abs(visual.lastPlayback.q_deg[5] - 200) < 0.001 &&
        Math.abs(visual.initialJoint6Readout - 200) < 0.01,
      'CAD viewer did not initialize at the exact extended-axis Home position',
      visual
    );

    const viewerRect = JSON.parse(await evaluate(send, `JSON.stringify((() => {
      const rect = document.getElementById('realRobotViewer').getBoundingClientRect();
      return {x: rect.x, y: rect.y, width: rect.width, height: rect.height};
    })())`));

    const zoomBefore = Number(await evaluate(
      send,
      'cadViewer.camera.position.distanceTo(cadViewer.orbitControls.target)'
    ));
    await evaluate(send, `(() => {
      const canvas = cadViewer.renderer.domElement;
      const rect = canvas.getBoundingClientRect();
      canvas.dispatchEvent(new WheelEvent('wheel', {
        bubbles: true,
        cancelable: true,
        clientX: rect.left + rect.width * 0.55,
        clientY: rect.top + rect.height * 0.5,
        deltaX: 0,
        deltaY: -280
      }));
    })()`);
    await new Promise((resolve) => setTimeout(resolve, 300));
    const zoomAfter = Number(await evaluate(
      send,
      'cadViewer.camera.position.distanceTo(cadViewer.orbitControls.target)'
    ));
    assert(zoomAfter < zoomBefore * 0.98, 'Mouse-wheel zoom did not change the CAD camera', {zoomBefore, zoomAfter});

    const transformSettings = JSON.parse(await evaluate(send, `(() => {
      document.querySelector('[data-transform-mode="rotate"]').click();
      document.getElementById('transformSpace').value = 'local';
      document.getElementById('transformSpace').dispatchEvent(new Event('change'));
      document.getElementById('transformSnap').value = 'normal';
      document.getElementById('transformSnap').dispatchEvent(new Event('change'));
      return JSON.stringify({
        mode: cadViewer.transformControls.getMode(),
        space: cadViewer.transformControls.space,
        translationSnap: cadViewer.transformControls.translationSnap,
        rotationSnap: cadViewer.transformControls.rotationSnap
      });
    })()`));
    assert(
      transformSettings.mode === 'rotate' &&
        transformSettings.space === 'local' &&
        Math.abs(transformSettings.translationSnap - 5) < 0.001 &&
        Math.abs(transformSettings.rotationSnap - Math.PI / 36) < 0.001,
      'Transform toolbar did not configure the gizmo',
      transformSettings
    );

    const manualBefore = JSON.parse(await evaluate(send, `(() => {
      window.__manualComputeOriginalFetch = window.fetch;
      window.__manualComputeRequests = {cad: 0, ik: 0};
      window.fetch = (input, options) => {
        const rawUrl = typeof input === 'string' ? input : input.url;
        const pathname = new URL(rawUrl, location.href).pathname;
        if (pathname === '/generate-cad-toolpath') window.__manualComputeRequests.cad += 1;
        if (pathname === '/solve-robot-ik') {
          window.__manualComputeRequests.ik += 1;
          window.__manualComputeRequests.homeJoints = JSON.parse(options.body).homeJoints;
        }
        return window.__manualComputeOriginalFetch(input, options);
      };
      return JSON.stringify({
        workpieceFrame: [...state.workpieceFrame],
        tcpFromFlange: [...state.tcpFromFlange],
        firstJoints: [...state.robotFrames[0].q_deg],
        robotFrameCount: state.robotFrames.length,
        playbackFrameCount: state.playbackFrames.length,
        homeJointsDeg: [...state.homeJointsDeg],
        homeInputs: readValues(homeJointInputs)
      });
    })()`));

    const workpiecePreview = JSON.parse(await evaluate(send, `(() => {
      cadViewer.selectTarget('workpiece');
      cadViewer.beginTransform();
      cadViewer.editRoots.workpiece.position.y += 20;
      cadViewer.editRoots.workpiece.updateMatrixWorld(true);
      cadViewer.changeTransform();
      return JSON.stringify({
        rootY: cadViewer.editRoots.workpiece.position.y,
        inputY: Number(document.getElementById('workpieceY').value),
        dirty: state.dirty,
        selected: document.getElementById('editTarget').value
      });
    })()`));
    assert(
      Math.abs(workpiecePreview.rootY - 20) < 0.001 &&
        Math.abs(workpiecePreview.inputY - 20) < 0.001 &&
        workpiecePreview.dirty === false &&
        workpiecePreview.selected === 'workpiece',
      'Workpiece did not move immediately with the CAD gizmo',
      workpiecePreview
    );
    await evaluate(send, 'cadViewer.commitTransform()');
    await new Promise((resolve) => setTimeout(resolve, 900));
    const afterWorkpieceEdit = JSON.parse(await evaluate(send, `JSON.stringify({
      requests: window.__manualComputeRequests,
      computeInFlight: state.computeInFlight,
      dirty: state.dirty,
      workpieceInput: readValues(workpiecePoseInputs),
      workpieceFrame: state.workpieceFrame,
      firstJoints: state.robotFrames[0].q_deg,
      robotFrameCount: state.robotFrames.length,
      playbackFrameCount: state.playbackFrames.length,
      homeJointsDeg: state.homeJointsDeg,
      homeInputs: readValues(homeJointInputs),
      status: document.getElementById('robotStatusText').textContent
    })`));
    assert(
      afterWorkpieceEdit.requests.cad === 0 && afterWorkpieceEdit.requests.ik === 0 &&
        !afterWorkpieceEdit.computeInFlight && afterWorkpieceEdit.dirty &&
        Math.abs(afterWorkpieceEdit.workpieceInput[1] - 20) < 0.001 &&
        JSON.stringify(afterWorkpieceEdit.workpieceFrame) === JSON.stringify(manualBefore.workpieceFrame) &&
        JSON.stringify(afterWorkpieceEdit.firstJoints) === JSON.stringify(manualBefore.firstJoints) &&
        afterWorkpieceEdit.robotFrameCount === manualBefore.robotFrameCount &&
        afterWorkpieceEdit.playbackFrameCount === manualBefore.playbackFrameCount &&
        JSON.stringify(afterWorkpieceEdit.homeJointsDeg) === JSON.stringify(manualBefore.homeJointsDeg) &&
        JSON.stringify(afterWorkpieceEdit.homeInputs) === JSON.stringify(manualBefore.homeInputs) &&
        afterWorkpieceEdit.status.includes('Press Compute'),
      'Workpiece gizmo commit should preview and mark the result stale without computing',
      {manualBefore, afterWorkpieceEdit}
    );

    await evaluate(send, `(() => {
      const desired = readValues(tcpPoseInputs);
      desired[4] += 5;
      cadViewer.selectTarget('tcp');
      cadViewer.beginTransform();
      cadViewer.previewPose('tcp', desired, cadViewerContext());
      cadViewer.changeTransform();
      cadViewer.commitTransform();
    })()`);
    await new Promise((resolve) => setTimeout(resolve, 900));
    const afterTcpEdit = JSON.parse(await evaluate(send, `JSON.stringify({
      requests: window.__manualComputeRequests,
      computeInFlight: state.computeInFlight,
      dirty: state.dirty,
      workpieceFrame: state.workpieceFrame,
      tcpFromFlange: state.tcpFromFlange,
      tcpInputs: readValues(tcpPoseInputs),
      firstJoints: state.robotFrames[0].q_deg,
      playbackFrameCount: state.playbackFrames.length,
      homeJointsDeg: state.homeJointsDeg,
      homeInputs: readValues(homeJointInputs),
      status: document.getElementById('robotStatusText').textContent
    })`));
    assert(
      afterTcpEdit.requests.cad === 0 && afterTcpEdit.requests.ik === 0 &&
        !afterTcpEdit.computeInFlight && afterTcpEdit.dirty &&
        Math.abs(afterTcpEdit.tcpInputs[4] + 85) < 0.01 &&
        JSON.stringify(afterTcpEdit.workpieceFrame) === JSON.stringify(manualBefore.workpieceFrame) &&
        JSON.stringify(afterTcpEdit.tcpFromFlange) === JSON.stringify(manualBefore.tcpFromFlange) &&
        JSON.stringify(afterTcpEdit.firstJoints) === JSON.stringify(manualBefore.firstJoints) &&
        afterTcpEdit.playbackFrameCount === manualBefore.playbackFrameCount &&
        JSON.stringify(afterTcpEdit.homeJointsDeg) === JSON.stringify(manualBefore.homeJointsDeg) &&
        JSON.stringify(afterTcpEdit.homeInputs) === JSON.stringify(manualBefore.homeInputs) &&
        afterTcpEdit.status.includes('Press Compute'),
      'TCP gizmo commit should preview and mark the result stale without computing',
      {manualBefore, afterTcpEdit}
    );

    await evaluate(send, "document.getElementById('computeRobot').click()");
    await waitFor(
      send,
      '!state.computeInFlight && !state.dirty && Math.abs(state.workpieceFrame[1] - 20) < 0.001 && ' +
        'Math.abs(state.tcpFromFlange[4] + 85) < 0.01',
      'Explicit Compute did not apply the gizmo-edited poses.'
    );
    const placement = JSON.parse(await evaluate(send, `JSON.stringify({
      requests: window.__manualComputeRequests,
      workpiece: state.workpieceFrame,
      tcp: state.tcpFromFlange,
      tcpInputs: readValues(tcpPoseInputs),
      joints: state.robotFrames[0].q_deg,
      processFrameCount: state.robotFrames.length,
      playbackFrameCount: state.playbackFrames.length,
      homeJointsDeg: state.homeJointsDeg,
      firstPlayback: state.playbackFrames[0],
      lastPlayback: state.playbackFrames.at(-1),
      selected: document.getElementById('editTarget').value,
      attached: cadViewer.transformControls.object?.name,
      status: document.getElementById('robotStatusText').textContent
    })`));
    await evaluate(send, `(() => {
      window.fetch = window.__manualComputeOriginalFetch;
      delete window.__manualComputeOriginalFetch;
    })()`);
    assert(
      placement.requests.cad === 0 && placement.requests.ik === 1 &&
        JSON.stringify(placement.requests.homeJoints) === JSON.stringify([0, -90, 90, 0, 0, 200]),
      'One Compute click should perform exactly one IK request after gizmo edits',
      placement
    );
    assert(Math.abs(placement.tcp[4] + 85) < 0.01, 'TCP rotation was not retained', placement);
    assert(
      placement.processFrameCount === 8 && placement.playbackFrameCount > placement.processFrameCount &&
        JSON.stringify(placement.homeJointsDeg) === JSON.stringify(placement.requests.homeJoints) &&
        placement.firstPlayback.phase === 'home_start' && placement.lastPlayback.phase === 'home_end' &&
        Math.abs(placement.firstPlayback.q_deg[5] - 200) < 0.001 &&
        Math.abs(placement.lastPlayback.q_deg[5] - 200) < 0.001,
      'Gizmo recomputation did not preserve Home or process-only frame counts',
      placement
    );
    assert(
      placement.joints.some((value, index) => Math.abs(value - manualBefore.firstJoints[index]) > 0.05),
      'TCP rotation did not produce a new IK solution',
      placement
    );
    assert(
      placement.selected === 'tcp' && placement.attached === 'tcp-placement-root',
      'TCP selection was not retained after recomputation',
      placement
    );

    const playback = JSON.parse(await evaluate(send, `(() => {
      const traces = cadViewer.traceObjects.filter((object) =>
        object?.userData.mesh && !['Floor', 'Stock', 'machining_tool'].includes(object.name)
      );
      goToFrame(0);
      const first = {
        phase: state.playbackFrames[state.playIndex].phase,
        joint6: Number(document.getElementById('joint6').textContent)
      };
      const before = traces.map((trace) => trace.userData.mesh.geometry.attributes.position.getX(0));
      goToFrame(state.figureFrameCount - 1);
      const last = {
        phase: state.playbackFrames[state.playIndex].phase,
        joint6: Number(document.getElementById('joint6').textContent)
      };
      const targetFrame = Math.max(1, Math.floor((state.figureFrameCount - 1) * 0.6));
      goToFrame(targetFrame);
      const after = traces.map((trace) => trace.userData.mesh.geometry.attributes.position.getX(0));
      const maxChange = Math.max(...after.map((value, index) => Math.abs(value - before[index])));
      return JSON.stringify({maxChange, playIndex: state.playIndex, targetFrame, first, last});
    })()`));
    assert(
      playback.playIndex === playback.targetFrame && playback.maxChange > 0.01 &&
        playback.first.phase === 'home_start' && playback.last.phase === 'home_end' &&
        Math.abs(playback.first.joint6 - 200) < 0.01 && Math.abs(playback.last.joint6 - 200) < 0.01,
      'Three.js robot geometry did not animate to the requested frame',
      playback
    );

    const screenshot = await send('Page.captureScreenshot', {
      format: 'png',
      clip: {...viewerRect, scale: 1},
      fromSurface: true
    });
    const screenshotPath = path.join(os.tmpdir(), 'cnc_cad_viewport.png');
    fs.writeFileSync(screenshotPath, Buffer.from(screenshot.data, 'base64'));

    assert(diagnostics.exceptions.length === 0, 'Browser exceptions occurred', diagnostics);
    assert(diagnostics.console.length === 0, 'Browser console errors occurred', diagnostics);
    console.log(JSON.stringify({visual, zoom: {before: zoomBefore, after: zoomAfter}, transformSettings, placement, playback, diagnostics}));
    console.log(`VIEWPORT_SCREENSHOT=${screenshotPath}`);
    socket.close();
  } finally {
    edge.kill();
  }
}

main().catch((error) => {
  console.error(error.stack || error);
  process.exitCode = 1;
});
