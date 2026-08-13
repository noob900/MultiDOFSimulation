// End-to-end smoke test for the locally served workstation.
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import {spawn} from 'node:child_process';

const DEBUG_PORT = 9223;
const TARGET_URL = 'http://127.0.0.1:8770/';
const EDGE_PATH =
  process.env.EDGE_PATH ||
  'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe';

async function waitForTarget() {
  for (let attempt = 0; attempt < 30; attempt += 1) {
    try {
      const response = await fetch(`http://127.0.0.1:${DEBUG_PORT}/json/list`);
      const targets = await response.json();
      const target = targets.find((item) => item.type === 'page' && item.url.startsWith(TARGET_URL));
      if (target) {
        return target;
      }
    } catch (_error) {
      // Edge may still be starting.
    }
    await new Promise((resolve) => setTimeout(resolve, 250));
  }
  throw new Error('CNC browser target was not found.');
}

async function connect(target) {
  const socket = new WebSocket(target.webSocketDebuggerUrl);
  await new Promise((resolve, reject) => {
    socket.onopen = resolve;
    socket.onerror = reject;
  });

  let nextId = 1;
  const pending = new Map();
  socket.onmessage = (event) => {
    const message = JSON.parse(event.data);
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
    send(method, params = {}) {
      return new Promise((resolve, reject) => {
        const id = nextId;
        nextId += 1;
        pending.set(id, {resolve, reject});
        socket.send(JSON.stringify({id, method, params}));
      });
    }
  };
}

async function waitForWorkstation(send) {
  for (let attempt = 0; attempt < 40; attempt += 1) {
    const evaluation = await send('Runtime.evaluate', {
      expression:
        "typeof state !== 'undefined' && " +
        "typeof computeRobotProgram === 'function' && " +
        "typeof CadWorkcellViewer !== 'undefined' && cadViewer !== null",
      returnByValue: true
    });
    if (evaluation.result?.value === true) {
      return;
    }
    await new Promise((resolve) => setTimeout(resolve, 250));
  }
  throw new Error('CNC workstation scripts did not finish loading.');
}

async function waitForEvaluation(send, expression, message, attempts = 180) {
  for (let attempt = 0; attempt < attempts; attempt += 1) {
    const evaluation = await send('Runtime.evaluate', {
      expression,
      returnByValue: true
    });
    if (evaluation.result?.value === true) {
      return;
    }
    await new Promise((resolve) => setTimeout(resolve, 500));
  }
  throw new Error(message);
}

async function main() {
  const profilePath = path.join(os.tmpdir(), `cnc-edge-smoke-${process.pid}`);
  const edge = spawn(
    EDGE_PATH,
    [
      '--headless=new',
      '--disable-gpu',
      '--hide-scrollbars',
      '--window-size=1440,1100',
      `--remote-debugging-port=${DEBUG_PORT}`,
      `--user-data-dir=${profilePath}`,
      TARGET_URL
    ],
    {stdio: 'ignore'}
  );

  try {
    const target = await waitForTarget();
    const {socket, send} = await connect(target);
    await send('Runtime.enable');
    await send('Page.enable');
    await send('DOM.enable');
    await waitForWorkstation(send);
    await send('Runtime.evaluate', {
      expression:
        "document.getElementById('pathPoints').value='12';" +
        "document.getElementById('pathPasses').value='3';" +
        'markProgramDirty();',
      awaitPromise: true
    });
    await send('Runtime.evaluate', {
      expression: 'computeRobotProgram()',
      awaitPromise: true,
      returnByValue: true
    });

    const evaluation = await send('Runtime.evaluate', {
      expression: `(() => {
        const firstPose = state.program[0].pose;
        const firstRotation = rotationFromAbc(firstPose.slice(3));
        const outward = normalizeVector([firstPose[0], firstPose[1], 0]);
        return JSON.stringify({
          robotFrames: state.robotFrames.length,
          playbackFrames: state.playbackFrames.length,
          animationFrames: state.figureFrameCount,
          traces: document.getElementById('realRobotViewer').data?.length || 0,
          status: document.getElementById('robotStatusText').textContent,
          timelineMax: document.getElementById('timeline').max,
          timelineDisabled: document.getElementById('timeline').disabled,
          programRows: document.querySelectorAll('#programBody tr').length,
          homeInputs: homeJointInputs.map((input) => Number(input.value)),
          homeState: state.homeJointsDeg,
          firstPlayback: state.playbackFrames[0],
          lastPlayback: state.playbackFrames.at(-1),
          displayedJoints: Array.from({length: 6}, (_unused, index) =>
            Number(document.getElementById('joint' + (index + 1)).textContent)
          ),
          programPoses: state.metrics?.program_poses,
          ikPoses: state.metrics?.ik_poses,
          frameOriginRows: document.querySelectorAll('#frameOriginsBody tr').length,
          machiningTool: document.getElementById('realRobotViewer').data
            ?.some((trace) => trace.name === 'machining_tool') || false,
          weldingTorch: document.getElementById('realRobotViewer').data
            ?.some((trace) => trace.name === 'fronius_mtb500i') || false,
          machiningPanels: document.querySelectorAll('[data-mode-panel="machining"]:not([hidden])').length,
          weldingPanels: document.querySelectorAll('[data-mode-panel="welding"]:not([hidden])').length,
          tcpXOutwardDot: dot(firstRotation.map((row) => row[0]), outward),
          tcpZUpDot: firstRotation[2][2],
          bodyScrollWidth: document.body.scrollWidth,
          bodyClientWidth: document.body.clientWidth,
          scrollY: window.scrollY
        });
      })()`,
      returnByValue: true
    });
    const result = JSON.parse(evaluation.result.value);
    if (
      result.robotFrames !== 12 ||
      result.playbackFrames !== result.animationFrames ||
      result.animationFrames <= result.robotFrames ||
      result.timelineDisabled ||
      result.traces < 1 ||
      result.programRows !== 12 ||
      JSON.stringify(result.homeInputs) !== JSON.stringify([0, -90, 90, 0, 0, 0]) ||
      JSON.stringify(result.homeState) !== JSON.stringify(result.homeInputs) ||
      result.firstPlayback?.phase !== 'home_start' ||
      result.lastPlayback?.phase !== 'home_end' ||
      JSON.stringify(result.firstPlayback?.q_deg) !== JSON.stringify(result.homeInputs) ||
      JSON.stringify(result.lastPlayback?.q_deg) !== JSON.stringify(result.homeInputs) ||
      JSON.stringify(result.displayedJoints) !== JSON.stringify(result.homeInputs) ||
      result.programPoses !== 12 ||
      result.ikPoses !== 12 ||
      result.frameOriginRows !== 4 ||
      result.machiningTool !== true ||
      result.weldingTorch !== false ||
      result.machiningPanels !== 2 ||
      result.weldingPanels !== 0 ||
      result.tcpXOutwardDot < 0.999999 ||
      result.tcpZUpDot < 0.999999 ||
      result.bodyScrollWidth !== result.bodyClientWidth ||
      result.scrollY !== 0
    ) {
      throw new Error(`Browser smoke test failed: ${JSON.stringify(result)}`);
    }

    const cancelEvaluation = await send('Runtime.evaluate', {
      expression: `(async () => {
        const originalFetch = window.fetch;
        let sawAbortSignal = false;
        let requestAborted = false;
        window.fetch = (url, options = {}) => {
          if (url !== '/solve-robot-ik') {
            return originalFetch(url, options);
          }
          sawAbortSignal = options.signal instanceof AbortSignal;
          return new Promise((_resolve, reject) => {
            const rejectAbort = () => {
              requestAborted = true;
              reject(new DOMException('The operation was aborted.', 'AbortError'));
            };
            if (options.signal?.aborted) {
              rejectAbort();
            } else {
              options.signal?.addEventListener('abort', rejectAbort, {once: true});
            }
          });
        };
        try {
          const computePromise = computeRobotProgram();
          await new Promise((resolve) => setTimeout(resolve, 0));
          const duringCompute = {
            inFlight: state.computeInFlight,
            label: document.getElementById('computeText').textContent,
            stopLabel: document.getElementById('stopPath').textContent,
            status: document.getElementById('robotStatusText').textContent,
            disabled: document.getElementById('computeRobot').disabled,
            homeDisabled: homeJointInputs.every((input) => input.disabled),
            cancelClass: document.getElementById('computeRobot').classList.contains('cancel-compute'),
            ariaBusy: document.getElementById('realRobotViewer').getAttribute('aria-busy')
          };
          document.getElementById('stopPath').click();
          const computeResult = await computePromise;
          await new Promise((resolve) => setTimeout(resolve, 0));
          let timeoutName = '';
          let timeoutMessage = '';
          try {
            await fetchJsonWithDeadline(
              '/solve-robot-ik',
              {method: 'POST'},
              {
                controller: new AbortController(),
                timeoutMs: 20,
                stageLabel: 'Test compute stage'
              }
            );
          } catch (error) {
            timeoutName = error.name;
            timeoutMessage = error.message;
          }
          return JSON.stringify({
            sawAbortSignal,
            requestAborted,
            computeResult,
            timeoutName,
            timeoutMessage,
            duringCompute,
            inFlight: state.computeInFlight,
            activeCompute: state.activeCompute !== null,
            label: document.getElementById('computeText').textContent,
            stopLabel: document.getElementById('stopPath').textContent,
            ariaBusy: document.getElementById('realRobotViewer').getAttribute('aria-busy'),
            status: document.getElementById('robotStatusText').textContent
          });
        } finally {
          window.fetch = originalFetch;
        }
      })()`,
      awaitPromise: true,
      returnByValue: true
    });
    const cancelResult = JSON.parse(cancelEvaluation.result.value);
    if (
      !cancelResult.sawAbortSignal ||
      !cancelResult.requestAborted ||
      cancelResult.computeResult !== false ||
      cancelResult.timeoutName !== 'TimeoutError' ||
      !cancelResult.timeoutMessage.includes('timed out') ||
      !cancelResult.duringCompute.inFlight ||
      cancelResult.duringCompute.label !== 'Stop Compute' ||
      cancelResult.duringCompute.stopLabel !== 'Stop Compute' ||
      !cancelResult.duringCompute.status.includes('step 1/1') ||
      !cancelResult.duringCompute.status.includes('elapsed') ||
      cancelResult.duringCompute.disabled ||
      !cancelResult.duringCompute.homeDisabled ||
      !cancelResult.duringCompute.cancelClass ||
      cancelResult.duringCompute.ariaBusy !== 'true' ||
      cancelResult.inFlight ||
      cancelResult.activeCompute ||
      cancelResult.label !== 'Compute Machining Program' ||
      cancelResult.stopLabel !== 'Stop' ||
      cancelResult.ariaBusy !== 'false' ||
      !cancelResult.status.includes('Computation stopped')
    ) {
      throw new Error(`Compute cancellation lifecycle failed: ${JSON.stringify(cancelResult)}`);
    }

    await send('Runtime.evaluate', {
      expression:
        "document.getElementById('operationMode').value='machining';" +
        "document.getElementById('operationMode').dispatchEvent(new Event('change'));",
      awaitPromise: true
    });
    const documentNode = await send('DOM.getDocument', {depth: 1});
    const fileInput = await send('DOM.querySelector', {
      nodeId: documentNode.root.nodeId,
      selector: '#workpieceFile'
    });
    await send('DOM.setFileInputFiles', {
      nodeId: fileInput.nodeId,
      files: [path.resolve('Slicing', 'StepRobotFrames', 'Adapter.stl')]
    });
    await waitForEvaluation(
      send,
      "state.workpieceFilename === 'Adapter.stl' && !state.uploadInFlight && !state.computeInFlight && " +
        'state.dirty === true && state.robotFrames.length === 0',
      'Adapter STL did not stop at the imported preview/setup stage.'
    );
    const importedPreviewEvaluation = await send('Runtime.evaluate', {
      expression: `JSON.stringify({
        dirty: state.dirty,
        computeInFlight: state.computeInFlight,
        robotFrames: state.robotFrames.length,
        workpieceTrace: document.getElementById('realRobotViewer').data
          ?.some((trace) => String(trace.name).startsWith('Workpiece') && String(trace.name).includes('Adapter.stl')) || false,
        machiningTool: document.getElementById('realRobotViewer').data
          ?.some((trace) => trace.name === 'machining_tool') || false,
        status: document.getElementById('robotStatusText').textContent,
        computeLabel: document.getElementById('computeText').textContent
      })`,
      returnByValue: true
    });
    const importedPreview = JSON.parse(importedPreviewEvaluation.result.value);
    if (
      importedPreview.dirty !== true ||
      importedPreview.computeInFlight !== false ||
      importedPreview.robotFrames !== 0 ||
      importedPreview.workpieceTrace !== true ||
      importedPreview.machiningTool !== false ||
      !importedPreview.status.includes('press Compute') ||
      importedPreview.computeLabel !== 'Compute Machining Program'
    ) {
      throw new Error(`Imported workpiece unexpectedly started IK: ${JSON.stringify(importedPreview)}`);
    }
    await send('Runtime.evaluate', {
      expression: 'computeRobotProgram()',
      awaitPromise: true,
      returnByValue: true
    });
    const importedEvaluation = await send('Runtime.evaluate', {
      expression: `(() => {
        const flangeRecord = state.robotFrames[0].frame_origins
          .find((record) => record.name === 'Robot flange');
        const flangeRotation = rotationFromAbc(flangeRecord.xyzabc.slice(3));
        return JSON.stringify({
          filename: state.workpieceFilename,
          assetId: state.workpieceAssetId,
          robotFrames: state.robotFrames.length,
          workpieceTrace: document.getElementById('realRobotViewer').data
            ?.some((trace) => String(trace.name).startsWith('Workpiece') && String(trace.name).includes('Adapter.stl')) || false,
          machiningTool: document.getElementById('realRobotViewer').data
            ?.some((trace) => trace.name === 'machining_tool') || false,
          stockSize: readValues(stockSizeInputs),
          toolType: document.getElementById('toolType').value,
          toolDiameter: Number(document.getElementById('toolDiameter').value),
          strategy: document.getElementById('strategyStatus').textContent,
          flangeZDownDot: -flangeRotation[2][2],
          maxTcpError: state.metrics?.max_tcp_error_mm
        });
      })()`,
      returnByValue: true
    });
    const importedResult = JSON.parse(importedEvaluation.result.value);
    if (
      importedResult.filename !== 'Adapter.stl' ||
      !importedResult.assetId ||
      importedResult.robotFrames !== 12 ||
      importedResult.workpieceTrace !== true ||
      importedResult.machiningTool !== true ||
      importedResult.stockSize[0] <= 38 ||
      importedResult.stockSize[2] <= 171.7 ||
      importedResult.toolType !== 'ball_nose' ||
      importedResult.toolDiameter <= 0 ||
      !importedResult.strategy.includes('Adapter.stl') ||
      importedResult.flangeZDownDot < 0.999999 ||
      importedResult.maxTcpError > 0.1
    ) {
      throw new Error(`Adapter import smoke test failed: ${JSON.stringify(importedResult)}`);
    }

    await send('Runtime.evaluate', {
      expression: `(() => {
        window.__manualComputeOriginalFetch = window.fetch;
        window.__manualComputeRequests = {cad: 0, ik: 0};
        window.__manualComputeSnapshot = {
          revision: state.programRevision,
          workpieceFrame: [...state.workpieceFrame],
          tcpFromFlange: [...state.tcpFromFlange],
          firstJoints: [...state.robotFrames[0].q_deg],
          robotFrameCount: state.robotFrames.length,
          playbackFrameCount: state.playbackFrames.length,
          homeJointsDeg: [...state.homeJointsDeg],
          homeInputs: readValues(homeJointInputs)
        };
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
      })()`,
      awaitPromise: true
    });
    await send('Runtime.evaluate', {
      expression:
        "document.getElementById('workpieceX').value='960';" +
        "document.getElementById('workpieceX').dispatchEvent(new Event('input',{bubbles:true}));" +
        "document.getElementById('workpieceC').value='2';" +
        "document.getElementById('workpieceC').dispatchEvent(new Event('input',{bubbles:true}));" +
        "document.getElementById('tcpX').value='305';" +
        "document.getElementById('tcpX').dispatchEvent(new Event('input',{bubbles:true}));" +
        "document.getElementById('tcpB').value='-89';" +
        "document.getElementById('tcpB').dispatchEvent(new Event('change',{bubbles:true}));" +
        "document.getElementById('homeJ6').value='200';" +
        "document.getElementById('homeJ6').dispatchEvent(new Event('input',{bubbles:true}));",
      awaitPromise: true
    });
    await new Promise((resolve) => setTimeout(resolve, 900));
    const manualDirtyEvaluation = await send('Runtime.evaluate', {
      expression: `JSON.stringify({
        requests: window.__manualComputeRequests,
        snapshot: window.__manualComputeSnapshot,
        revision: state.programRevision,
        dirty: state.dirty,
        computeInFlight: state.computeInFlight,
        workpieceFrame: state.workpieceFrame,
        tcpFromFlange: state.tcpFromFlange,
        firstJoints: state.robotFrames[0].q_deg,
        robotFrameCount: state.robotFrames.length,
        playbackFrameCount: state.playbackFrames.length,
        homeJointsDeg: state.homeJointsDeg,
        homeInputs: readValues(homeJointInputs),
        workpieceInput: Number(document.getElementById('workpieceX').value),
        tcpInput: Number(document.getElementById('tcpX').value),
        status: document.getElementById('robotStatusText').textContent
      })`,
      returnByValue: true
    });
    const manualDirty = JSON.parse(manualDirtyEvaluation.result.value);
    if (
      manualDirty.requests.cad !== 0 ||
      manualDirty.requests.ik !== 0 ||
      manualDirty.revision <= manualDirty.snapshot.revision ||
      manualDirty.dirty !== true ||
      manualDirty.computeInFlight ||
      manualDirty.workpieceInput !== 960 ||
      manualDirty.tcpInput !== 305 ||
      manualDirty.homeInputs[5] !== 200 ||
      JSON.stringify(manualDirty.homeJointsDeg) !== JSON.stringify(manualDirty.snapshot.homeJointsDeg) ||
      JSON.stringify(manualDirty.workpieceFrame) !== JSON.stringify(manualDirty.snapshot.workpieceFrame) ||
      JSON.stringify(manualDirty.tcpFromFlange) !== JSON.stringify(manualDirty.snapshot.tcpFromFlange) ||
      JSON.stringify(manualDirty.firstJoints) !== JSON.stringify(manualDirty.snapshot.firstJoints) ||
      manualDirty.robotFrameCount !== manualDirty.snapshot.robotFrameCount ||
      manualDirty.playbackFrameCount !== manualDirty.snapshot.playbackFrameCount ||
      !manualDirty.status.includes('Press Compute')
    ) {
      throw new Error(`Pose edits unexpectedly computed a program: ${JSON.stringify(manualDirty)}`);
    }
    const manualComputeEvaluation = await send('Runtime.evaluate', {
      expression: `(async () => {
        try {
          const computeResult = await computeRobotProgram();
          return JSON.stringify({
            computeResult,
            requests: window.__manualComputeRequests,
            snapshot: window.__manualComputeSnapshot,
            dirty: state.dirty,
            workpieceFrame: state.workpieceFrame,
            tcpFromFlange: state.tcpFromFlange,
            firstJoints: state.robotFrames[0].q_deg,
            robotFrameCount: state.robotFrames.length,
            playbackFrameCount: state.playbackFrames.length,
            homeJointsDeg: state.homeJointsDeg,
            firstPlayback: state.playbackFrames[0],
            lastPlayback: state.playbackFrames.at(-1),
            programPoses: state.metrics?.program_poses,
            ikPoses: state.metrics?.ik_poses,
            maxTcpError: state.metrics?.max_tcp_error_mm,
            status: document.getElementById('robotStatusText').textContent,
            firstReadout: (() => {
              goToFrame(0);
              return Number(document.getElementById('joint6').textContent);
            })(),
            lastReadout: (() => {
              goToFrame(state.figureFrameCount - 1);
              const value = Number(document.getElementById('joint6').textContent);
              goToFrame(0);
              return value;
            })()
          });
        } finally {
          window.fetch = window.__manualComputeOriginalFetch;
          delete window.__manualComputeOriginalFetch;
        }
      })()`,
      awaitPromise: true,
      returnByValue: true
    });
    const manualCompute = JSON.parse(manualComputeEvaluation.result.value);
    if (
      manualCompute.computeResult !== true ||
      manualCompute.requests.cad !== 1 ||
      manualCompute.requests.ik !== 1 ||
      JSON.stringify(manualCompute.requests.homeJoints) !== JSON.stringify([0, -90, 90, 0, 0, 200]) ||
      manualCompute.dirty ||
      Math.abs(manualCompute.workpieceFrame[0] - 960) > 0.001 ||
      Math.abs(manualCompute.workpieceFrame[5] - 2) > 0.001 ||
      Math.abs(manualCompute.tcpFromFlange[0] - 305) > 0.001 ||
      Math.abs(manualCompute.tcpFromFlange[4] + 89) > 0.01 ||
      manualCompute.robotFrameCount !== manualCompute.snapshot.robotFrameCount ||
      manualCompute.playbackFrameCount <= manualCompute.robotFrameCount ||
      JSON.stringify(manualCompute.homeJointsDeg) !== JSON.stringify(manualCompute.requests.homeJoints) ||
      manualCompute.firstPlayback?.phase !== 'home_start' ||
      manualCompute.lastPlayback?.phase !== 'home_end' ||
      Math.abs(manualCompute.firstPlayback?.q_deg?.[5] - 200) > 0.001 ||
      Math.abs(manualCompute.lastPlayback?.q_deg?.[5] - 200) > 0.001 ||
      Math.abs(manualCompute.firstReadout - 200) > 0.01 ||
      Math.abs(manualCompute.lastReadout - 200) > 0.01 ||
      manualCompute.programPoses !== manualCompute.robotFrameCount ||
      manualCompute.ikPoses !== manualCompute.robotFrameCount ||
      !manualCompute.firstJoints.some(
        (value, index) => Math.abs(value - manualCompute.snapshot.firstJoints[index]) > 0.1
      ) ||
      manualCompute.maxTcpError > 0.1 ||
      !manualCompute.status.includes('Robot program ready')
    ) {
      throw new Error(`Manual pose compute failed: ${JSON.stringify(manualCompute)}`);
    }

    await send('Runtime.evaluate', {
      expression:
        "document.getElementById('operationMode').value='welding';" +
        "document.getElementById('operationMode').dispatchEvent(new Event('change'));",
      awaitPromise: true
    });

    await send('DOM.setFileInputFiles', {
      nodeId: fileInput.nodeId,
      files: [path.resolve('Slicing', 'assets', 'workpieces', 'Ramp.stl')]
    });
    await waitForEvaluation(
      send,
      "state.workpieceFilename === 'Ramp.stl' && !state.uploadInFlight && !state.computeInFlight && " +
        'state.dirty === true && state.robotFrames.length === 0',
      'Ramp STL did not stop at the welding preview/setup stage.'
    );
    await send('Runtime.evaluate', {
      expression:
        "document.getElementById('pathPoints').value='32';" +
        'markProgramDirty();',
      awaitPromise: true
    });

    const edgeButtonEvaluation = await send('Runtime.evaluate', {
      expression: `(async () => {
        document.getElementById('pathType').value = 'seam_edge';
        document.getElementById('pathType').dispatchEvent(new Event('change', {bubbles: true}));
        await computeRobotProgram();
        const inactiveAfterCompute = !state.weldEdgeSelectionActive;
        document.getElementById('realRobotViewer').scrollIntoView({block: 'center'});
        const button = document.getElementById('viewportSelectWeldEdge');
        const rect = button.getBoundingClientRect();
        const x = rect.left + rect.width * 0.5;
        const y = rect.top + rect.height * 0.5;
        const topElement = document.elementFromPoint(x, y);
        return JSON.stringify({
          x,
          y,
          inactiveAfterCompute,
          visible: rect.width > 0 && rect.height > 0 && x >= 0 && x <= innerWidth && y >= 0 &&
            y <= innerHeight && (topElement === button || button.contains(topElement))
        });
      })()`,
      awaitPromise: true,
      returnByValue: true
    });
    const edgeButton = JSON.parse(edgeButtonEvaluation.result.value);
    if (!edgeButton.inactiveAfterCompute || !edgeButton.visible) {
      throw new Error(`Viewport edge picker is not directly usable: ${JSON.stringify(edgeButton)}`);
    }
    for (const type of ['mouseMoved', 'mousePressed', 'mouseReleased']) {
      await send('Input.dispatchMouseEvent', {
        type,
        x: edgeButton.x,
        y: edgeButton.y,
        button: type === 'mouseMoved' ? 'none' : 'left',
        buttons: type === 'mousePressed' ? 1 : 0,
        clickCount: type === 'mouseMoved' ? 0 : 1
      });
    }
    await waitForEvaluation(
      send,
      'state.weldEdgeSelectionActive === true',
      'Clicking the visible viewport control did not start edge picking.'
    );

    const edgePickEvaluation = await send('Runtime.evaluate', {
      expression: `(() => {
        cadViewer.editRoots.workpiece?.updateMatrixWorld(true);
        cadViewer.camera.updateMatrixWorld(true);
        const rect = cadViewer.renderer.domElement.getBoundingClientRect();
        for (const line of cadViewer.weldEdgeObjects) {
          const positions = line.geometry.getAttribute('position');
          for (let index = 0; index < positions.count - 1; index += 1) {
            const start = cadViewer.camera.position.clone().set(
              positions.getX(index), positions.getY(index), positions.getZ(index)
            );
            const end = cadViewer.camera.position.clone().set(
              positions.getX(index + 1), positions.getY(index + 1), positions.getZ(index + 1)
            );
            const projectedStart = start.clone();
            const projectedEnd = end.clone();
            line.localToWorld(projectedStart);
            line.localToWorld(projectedEnd);
            projectedStart.project(cadViewer.camera);
            projectedEnd.project(cadViewer.camera);
            const segmentX = (projectedEnd.x - projectedStart.x) * rect.width * 0.5;
            const segmentY = -(projectedEnd.y - projectedStart.y) * rect.height * 0.5;
            const screenLength = Math.hypot(segmentX, segmentY);
            if (screenLength < 1) continue;
            const normalX = -segmentY / screenLength;
            const normalY = segmentX / screenLength;
            for (const progress of [0.2, 0.5, 0.8]) {
              const world = start.clone().lerp(end, progress);
              line.localToWorld(world);
              const projected = world.clone().project(cadViewer.camera);
              if (projected.z < -1 || projected.z > 1) continue;
              const baseClientX = rect.left + (projected.x + 1) * rect.width * 0.5;
              const baseClientY = rect.top + (1 - projected.y) * rect.height * 0.5;
              for (const offsetPixels of [8, -8, 6, -6]) {
                const clientX = baseClientX + normalX * offsetPixels;
                const clientY = baseClientY + normalY * offsetPixels;
                if (
                  clientX < Math.max(0, rect.left) || clientX > Math.min(window.innerWidth, rect.right) ||
                  clientY < Math.max(0, rect.top) || clientY > Math.min(window.innerHeight, rect.bottom)
                ) continue;
                cadViewer.updatePointerFromEvent({clientX, clientY});
                const hitId = cadViewer.pickWeldEdgeAtCurrentPointer();
                if (hitId === line.userData.weldEdgeId) {
                  return JSON.stringify({
                    x: clientX,
                    y: clientY,
                    offsetPixels: Math.abs(offsetPixels),
                    edgeId: hitId,
                    edgeCount: state.weldEdges.length,
                    selectionActive: state.weldEdgeSelectionActive,
                    gizmoDetached: cadViewer.transformControls.object === undefined,
                    hintVisible: !cadViewer.weldEdgeHint.hidden,
                    viewportButtonActive: document.getElementById('viewportSelectWeldEdge')
                      .classList.contains('active')
                  });
                }
              }
            }
          }
        }
        return JSON.stringify({edgeId: null, edgeCount: state.weldEdges.length});
      })()`,
      returnByValue: true
    });
    const edgePick = JSON.parse(edgePickEvaluation.result.value);
    if (
      !edgePick.edgeId || edgePick.edgeCount < 1 || !edgePick.selectionActive ||
      !edgePick.gizmoDetached || !edgePick.hintVisible || !edgePick.viewportButtonActive ||
      edgePick.offsetPixels < 6
    ) {
      throw new Error(`No visible selectable weld edge was found: ${JSON.stringify(edgePick)}`);
    }
    await send('Input.dispatchMouseEvent', {
      type: 'mouseMoved',
      x: edgePick.x,
      y: edgePick.y,
      button: 'none',
      buttons: 0,
      clickCount: 0
    });
    await waitForEvaluation(
      send,
      `cadViewer.hoveredWeldEdgeId === ${JSON.stringify(edgePick.edgeId)}`,
      'The realistically offset edge pointer did not produce a hover target.'
    );
    const hoveredEdgeEvaluation = await send('Runtime.evaluate', {
      expression: `cadViewer.weldEdgeObjects.find(
        (line) => line.userData.weldEdgeId === ${JSON.stringify(edgePick.edgeId)}
      )?.material.color.getHexString()`,
      returnByValue: true
    });
    if (hoveredEdgeEvaluation.result.value !== 'ffe04a') {
      throw new Error(`Hovered weld edge was not visibly highlighted: ${hoveredEdgeEvaluation.result.value}`);
    }
    for (const type of ['mousePressed', 'mouseReleased']) {
      await send('Input.dispatchMouseEvent', {
        type,
        x: edgePick.x,
        y: edgePick.y,
        button: 'left',
        buttons: type === 'mousePressed' ? 1 : 0,
        clickCount: 1
      });
    }
    await waitForEvaluation(
      send,
      `state.selectedWeldEdgeId === ${JSON.stringify(edgePick.edgeId)} && ` +
        "document.getElementById('pathType').value === 'seam_edge'",
      'Clicking a highlighted workpiece edge did not select it as the weld seam.'
    );
    const selectedEdgeEvaluation = await send('Runtime.evaluate', {
      expression: `(() => {
        const selectedLine = cadViewer.weldEdgeObjects.find(
          (line) => line.userData.weldEdgeId === state.selectedWeldEdgeId
        );
        const reverse = document.getElementById('reverseWeldEdge');
        reverse.checked = true;
        reverse.dispatchEvent(new Event('change', {bubbles: true}));
        return JSON.stringify({
          selectedEdgeId: state.selectedWeldEdgeId,
          operation: document.getElementById('pathType').value,
          reverse: state.reverseWeldEdge,
          selectedColor: selectedLine?.material.color.getHexString(),
          status: document.getElementById('weldEdgeStatus').textContent
        });
      })()`,
      returnByValue: true
    });
    const selectedEdge = JSON.parse(selectedEdgeEvaluation.result.value);
    if (
      selectedEdge.selectedEdgeId !== edgePick.edgeId ||
      selectedEdge.operation !== 'seam_edge' ||
      selectedEdge.reverse !== true ||
      selectedEdge.selectedColor !== 'ff6b16' ||
      !selectedEdge.status.includes('reverse direction')
    ) {
      throw new Error(`Weld edge selection controls failed: ${JSON.stringify(selectedEdge)}`);
    }
    const selectionFinishedEvaluation = await send('Runtime.evaluate', {
      expression: `JSON.stringify({
        selectionActive: state.weldEdgeSelectionActive,
        hintHidden: cadViewer.weldEdgeHint.hidden,
        gizmoAttached: cadViewer.transformControls.object?.name === 'workpiece-placement-root'
      })`,
      returnByValue: true
    });
    const selectionFinished = JSON.parse(selectionFinishedEvaluation.result.value);
    if (
      selectionFinished.selectionActive ||
      !selectionFinished.hintHidden ||
      !selectionFinished.gizmoAttached
    ) {
      throw new Error(`Edge picking did not finish cleanly: ${JSON.stringify(selectionFinished)}`);
    }
    const selectedComputeEvaluation = await send('Runtime.evaluate', {
      expression: `(async () => {
        const originalFetch = window.fetch;
        const requests = {cad: 0, ik: 0};
        window.fetch = (input, options) => {
          const rawUrl = typeof input === 'string' ? input : input.url;
          const pathname = new URL(rawUrl, location.href).pathname;
          if (pathname === '/generate-cad-toolpath') requests.cad += 1;
          if (pathname === '/solve-robot-ik') requests.ik += 1;
          return originalFetch(input, options);
        };
        try {
          const computeResult = await computeRobotProgram();
          return JSON.stringify({computeResult, requests});
        } finally {
          window.fetch = originalFetch;
        }
      })()`,
      awaitPromise: true,
      returnByValue: true
    });
    const selectedCompute = JSON.parse(selectedComputeEvaluation.result.value);
    if (
      selectedCompute.computeResult !== true ||
      selectedCompute.requests.cad !== 1 ||
      selectedCompute.requests.ik !== 1
    ) {
      throw new Error(`Selected-edge compute was not exactly once: ${JSON.stringify(selectedCompute)}`);
    }
    const weldingEvaluation = await send('Runtime.evaluate', {
      expression: `JSON.stringify({
        mode: state.mode,
        robotFrames: state.robotFrames.length,
        machiningTool: document.getElementById('realRobotViewer').data
          ?.some((trace) => trace.name === 'machining_tool') || false,
        weldingTorch: document.getElementById('realRobotViewer').data
          ?.some((trace) => trace.name === 'fronius_mtb500i') || false,
        workpieceTrace: document.getElementById('realRobotViewer').data
          ?.some((trace) => String(trace.name).startsWith('Workpiece') && String(trace.name).includes('Ramp.stl')) || false,
        machiningPanels: document.querySelectorAll('[data-mode-panel="machining"]:not([hidden])').length,
        weldingPanels: document.querySelectorAll('[data-mode-panel="welding"]:not([hidden])').length,
        heatInput: Number(document.getElementById('heatInput').textContent),
        collisionStatus: state.metrics?.collision_status,
        minimumToolClearance: state.metrics?.minimum_tool_clearance_mm,
        collisionCheckedFrames: state.metrics?.collision_checked_frames,
        requestedClearance: Number(document.getElementById('weldingClearance').value),
        standoff: Number(document.getElementById('weldingStandoff').value),
        operation: document.getElementById('pathType').value,
        selectedEdgeId: state.selectedWeldEdgeId,
        reverseWeldEdge: state.reverseWeldEdge,
        poses: state.program.length,
        processFrames: state.robotFrames.length,
        playbackFrames: state.playbackFrames.length,
        homeInput: readValues(homeJointInputs),
        homeJointsDeg: state.homeJointsDeg,
        firstPlayback: state.playbackFrames[0],
        lastPlayback: state.playbackFrames.at(-1),
        pathCollisionStatus: state.collisionReport?.status,
        edgeObjects: cadViewer.weldEdgeObjects.length,
        selectedEdgeVisible: cadViewer.weldEdgeObjects.some(
          (line) => line.userData.weldEdgeId === state.selectedWeldEdgeId && line.visible
        ),
        clearanceMetric: document.getElementById('metricToolClearance').textContent,
        tcpPose: readValues(tcpPoseInputs),
        frameOriginRows: document.querySelectorAll('#frameOriginsBody tr').length,
        scrollX: window.scrollX
      })`,
      returnByValue: true
    });
    const weldingResult = JSON.parse(weldingEvaluation.result.value);
    if (
      weldingResult.mode !== 'welding' ||
      weldingResult.robotFrames < 2 ||
      weldingResult.machiningTool !== false ||
      weldingResult.weldingTorch !== true ||
      weldingResult.workpieceTrace !== true ||
      weldingResult.machiningPanels !== 0 ||
      weldingResult.weldingPanels !== 2 ||
      weldingResult.heatInput <= 0 ||
      weldingResult.collisionStatus !== 'clear' ||
      weldingResult.minimumToolClearance < weldingResult.requestedClearance ||
      weldingResult.collisionCheckedFrames < 1 ||
      weldingResult.standoff <= 0 ||
      weldingResult.operation !== 'seam_edge' ||
      weldingResult.selectedEdgeId !== edgePick.edgeId ||
      weldingResult.reverseWeldEdge !== true ||
      weldingResult.poses < 2 ||
      weldingResult.processFrames !== weldingResult.poses ||
      weldingResult.playbackFrames <= weldingResult.processFrames ||
      JSON.stringify(weldingResult.homeInput) !== JSON.stringify([0, -90, 90, 0, 0, 200]) ||
      JSON.stringify(weldingResult.homeJointsDeg) !== JSON.stringify(weldingResult.homeInput) ||
      weldingResult.firstPlayback?.phase !== 'home_start' ||
      weldingResult.lastPlayback?.phase !== 'home_end' ||
      Math.abs(weldingResult.firstPlayback?.q_deg?.[5] - 200) > 0.001 ||
      Math.abs(weldingResult.lastPlayback?.q_deg?.[5] - 200) > 0.001 ||
      weldingResult.pathCollisionStatus !== 'clear' ||
      weldingResult.edgeObjects < 1 ||
      weldingResult.selectedEdgeVisible !== true ||
      !weldingResult.clearanceMetric.includes('mm') ||
      weldingResult.tcpPose.length !== 6 ||
      weldingResult.frameOriginRows !== 4 ||
      weldingResult.scrollX !== 0
    ) {
      throw new Error(`Welding browser smoke test failed: ${JSON.stringify(weldingResult)}`);
    }

    const screenshot = await send('Page.captureScreenshot', {format: 'png', fromSurface: true});
    const screenshotPath = path.join(os.tmpdir(), 'cnc_workstation_computed.png');
    fs.writeFileSync(screenshotPath, Buffer.from(screenshot.data, 'base64'));

    await send('Emulation.setDeviceMetricsOverride', {
      width: 390,
      height: 844,
      deviceScaleFactor: 1,
      mobile: true
    });
    await send('Page.reload', {ignoreCache: true});
    await waitForWorkstation(send);
    const mobileEvaluation = await send('Runtime.evaluate', {
      expression: `JSON.stringify({
        bodyScrollWidth: document.body.scrollWidth,
        bodyClientWidth: document.body.clientWidth,
        modeSelectorVisible: document.getElementById('operationMode').offsetParent !== null,
        workpieceInputVisible: document.getElementById('workpieceFile').offsetParent !== null,
        tcpInputs: tcpPoseInputs.filter((input) => input.offsetParent !== null).length,
        homeInputs: homeJointInputs.filter((input) => input.offsetParent !== null).length
      })`,
      returnByValue: true
    });
    const mobileResult = JSON.parse(mobileEvaluation.result.value);
    if (
      mobileResult.bodyScrollWidth !== mobileResult.bodyClientWidth ||
      mobileResult.modeSelectorVisible !== true ||
      mobileResult.workpieceInputVisible !== true ||
      mobileResult.tcpInputs !== 6 ||
      mobileResult.homeInputs !== 6
    ) {
      throw new Error(`Mobile browser smoke test failed: ${JSON.stringify(mobileResult)}`);
    }
    const mobileScreenshot = await send('Page.captureScreenshot', {format: 'png', fromSurface: true});
    const mobileScreenshotPath = path.join(os.tmpdir(), 'cnc_workstation_mobile.png');
    fs.writeFileSync(mobileScreenshotPath, Buffer.from(mobileScreenshot.data, 'base64'));

    console.log(JSON.stringify({
      machining: result,
      imported: importedResult,
      manualPoseCompute: manualCompute,
      selectedEdge,
      selectedEdgeCompute: selectedCompute,
      welding: weldingResult
    }));
    console.log(`SCREENSHOT=${screenshotPath}`);
    console.log(`MOBILE_SCREENSHOT=${mobileScreenshotPath}`);
    socket.close();
  } finally {
    edge.kill();
  }
}

main().catch((error) => {
  console.error(error.stack || error);
  process.exitCode = 1;
});
