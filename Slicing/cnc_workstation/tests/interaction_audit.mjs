// Live interaction audit for every workstation control group.
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import {spawn} from 'node:child_process';

const DEBUG_PORT = 9224;
const TARGET_URL = 'http://127.0.0.1:8770/';
const EDGE_PATH =
  process.env.EDGE_PATH ||
  'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe';

function assert(condition, message, details = undefined) {
  if (!condition) {
    throw new Error(details === undefined ? message : `${message}: ${JSON.stringify(details)}`);
  }
}

async function waitForTarget() {
  for (let attempt = 0; attempt < 40; attempt += 1) {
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
  throw new Error('Interaction-audit browser target was not found.');
}

async function connect(target) {
  const socket = new WebSocket(target.webSocketDebuggerUrl);
  await new Promise((resolve, reject) => {
    socket.onopen = resolve;
    socket.onerror = reject;
  });

  let nextId = 1;
  const pending = new Map();
  const diagnostics = {exceptions: [], consoleErrors: [], failedRequests: []};
  socket.onmessage = (event) => {
    const message = JSON.parse(event.data);
    if (message.id && pending.has(message.id)) {
      const handlers = pending.get(message.id);
      pending.delete(message.id);
      if (message.error) {
        handlers.reject(new Error(message.error.message));
      } else {
        handlers.resolve(message.result);
      }
      return;
    }
    if (message.method === 'Runtime.exceptionThrown') {
      diagnostics.exceptions.push(
        message.params.exceptionDetails?.exception?.description ||
        message.params.exceptionDetails?.text ||
        'Runtime exception'
      );
    }
    if (
      message.method === 'Runtime.consoleAPICalled' &&
      ['error', 'assert'].includes(message.params.type)
    ) {
      diagnostics.consoleErrors.push(
        message.params.args.map((argument) => argument.value || argument.description || '').join(' ')
      );
    }
    if (message.method === 'Network.loadingFailed' && !message.params.canceled) {
      diagnostics.failedRequests.push(message.params.errorText || message.params.requestId);
    }
  };

  return {
    socket,
    diagnostics,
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

async function evaluate(send, expression) {
  const result = await send('Runtime.evaluate', {
    expression,
    awaitPromise: true,
    returnByValue: true,
    userGesture: true
  });
  if (result.exceptionDetails) {
    throw new Error(result.exceptionDetails.exception?.description || result.exceptionDetails.text);
  }
  return result.result?.value;
}

async function jsonEvaluate(send, expression) {
  return JSON.parse(
    await evaluate(send, `(async () => JSON.stringify(await (${expression})))()`)
  );
}

async function waitForEvaluation(send, expression, message, attempts = 240) {
  for (let attempt = 0; attempt < attempts; attempt += 1) {
    if (await evaluate(send, expression)) {
      return;
    }
    await new Promise((resolve) => setTimeout(resolve, 250));
  }
  throw new Error(message);
}

async function waitForFile(filePath) {
  for (let attempt = 0; attempt < 80; attempt += 1) {
    if (fs.existsSync(filePath) && fs.statSync(filePath).size > 0) {
      return;
    }
    await new Promise((resolve) => setTimeout(resolve, 250));
  }
  throw new Error(`Download did not finish: ${filePath}`);
}

async function main() {
  const profilePath = path.join(os.tmpdir(), `cnc-edge-audit-${process.pid}`);
  const downloadPath = path.join(os.tmpdir(), `cnc-download-audit-${process.pid}`);
  fs.mkdirSync(downloadPath, {recursive: true});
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
    const {socket, diagnostics, send} = await connect(target);
    await send('Runtime.enable');
    await send('Page.enable');
    await send('Network.enable');
    await send('Browser.setDownloadBehavior', {behavior: 'allow', downloadPath});
    await waitForEvaluation(
      send,
      "typeof state !== 'undefined' && typeof CadWorkcellViewer !== 'undefined' && " +
        "cadViewer !== null && document.getElementById('serverStatus').classList.contains('online')",
      'The live workstation did not finish loading.'
    );

    const requiredControls = [
      'operationMode', 'calculate', 'resetCalculator', 'calculateWelding', 'resetWelding',
      'uploadWorkpiece', 'computeRobot', 'resetSimulation', 'firstFrame', 'previousFrame',
      'playPath', 'nextFrame', 'lastFrame', 'stopPath', 'timeline', 'playbackSpeed',
      'exportCsv', 'exportJson', 'clearMessages', 'showFrames', 'showToolpath', 'showStock',
      'editTarget', 'transformSpace', 'transformSnap',
      'homeJ1', 'homeJ2', 'homeJ3', 'homeJ4', 'homeJ5', 'homeJ6'
    ];
    const missingControls = await evaluate(
      send,
      `(${JSON.stringify(requiredControls)}).filter((id) => !document.getElementById(id))`
    );
    assert(missingControls.length === 0, 'Required controls are missing', missingControls);

    const initialHome = await jsonEvaluate(send, `({
      values: homeJointInputs.map((input) => Number(input.value)),
      limits: homeJointInputs.map((input) => [Number(input.min), Number(input.max)]),
      stateValue: state.homeJointsDeg
    })`);
    assert(
      JSON.stringify(initialHome.values) === JSON.stringify([0, -90, 90, 0, 0, 0]) &&
        JSON.stringify(initialHome.limits) === JSON.stringify([
          [-170, 170], [-190, 45], [-120, 156], [-185, 185], [-120, 120], [-350, 350]
        ]) && initialHome.stateValue === null,
      'Home joint controls did not load the documented defaults and limits',
      initialHome
    );

    const calculator = await jsonEvaluate(send, `(() => {
      const values = {toolDiameter: 10, flutes: 2, cuttingSpeed: 200, chipLoad: 0.05, axialDepth: 4, radialDepth: 2};
      Object.entries(values).forEach(([id, value]) => { byId(id).value = value; });
      byId('calculate').click();
      const number = (id) => Number(byId(id).textContent.replaceAll(',', ''));
      return {rpm: number('rpm'), feed: number('feedRate'), mrr: number('mrr')};
    })()`);
    assert(Math.abs(calculator.rpm - 6366) <= 1, 'Machining Calculate returned the wrong RPM', calculator);
    assert(Math.abs(calculator.feed - 637) <= 1, 'Machining Calculate returned the wrong feed', calculator);
    assert(Math.abs(calculator.mrr - 5093) <= 1, 'Machining Calculate returned the wrong MRR', calculator);

    const liveRpm = await evaluate(send, `(() => {
      byId('cuttingSpeed').value = 100;
      byId('cuttingSpeed').dispatchEvent(new Event('input', {bubbles: true}));
      return Number(byId('rpm').textContent.replaceAll(',', ''));
    })()`);
    assert(Math.abs(liveRpm - 3183) <= 1, 'Machining inputs did not recalculate live', liveRpm);
    const machiningReset = await jsonEvaluate(send, `(() => {
      byId('resetCalculator').click();
      return {diameter: Number(byId('toolDiameter').value), speed: Number(byId('cuttingSpeed').value)};
    })()`);
    assert(machiningReset.diameter === 10 && machiningReset.speed === 250, 'Machining Reset failed', machiningReset);

    const unitResult = await jsonEvaluate(send, `(() => {
      byId('homeJ6').value = 200;
      byId('homeJ6').dispatchEvent(new Event('input', {bubbles: true}));
      document.querySelector('[data-unit-mode="imperial"]').click();
      const imperial = {
        mode: state.unitMode,
        feedUnit: byId('feedUnit').textContent,
        active: document.querySelector('[data-unit-mode="imperial"]').classList.contains('active'),
        homeJ6: Number(byId('homeJ6').value)
      };
      document.querySelector('[data-unit-mode="metric"]').click();
      return {imperial, restored: state.unitMode, restoredHomeJ6: Number(byId('homeJ6').value)};
    })()`);
    assert(
      unitResult.imperial.mode === 'imperial' && unitResult.imperial.feedUnit === 'IPM' &&
        unitResult.imperial.active && unitResult.imperial.homeJ6 === 200 &&
        unitResult.restored === 'metric' && unitResult.restoredHomeJ6 === 200,
      'Metric/Imperial controls failed',
      unitResult
    );

    const welding = await jsonEvaluate(send, `(() => {
      byId('operationMode').value = 'welding';
      byId('operationMode').dispatchEvent(new Event('change', {bubbles: true}));
      byId('weldVoltage').value = 30;
      byId('weldVoltage').dispatchEvent(new Event('input', {bubbles: true}));
      const livePower = Number(byId('arcPower').textContent);
      byId('weldVoltage').value = 28;
      byId('calculateWelding').click();
      const buttonPower = Number(byId('arcPower').textContent);
      byId('resetWelding').click();
      return {
        mode: state.mode,
        visiblePanels: document.querySelectorAll('[data-mode-panel="welding"]:not([hidden])').length,
        options: byId('pathType').options.length,
        livePower,
        buttonPower,
        resetVoltage: Number(byId('weldVoltage').value),
        resetPower: Number(byId('arcPower').textContent)
      };
    })()`);
    assert(
      welding.mode === 'welding' && welding.visiblePanels === 2 && welding.options === 4 &&
        Math.abs(welding.livePower - 6.6) < 0.001 && Math.abs(welding.buttonPower - 6.16) < 0.001 &&
        welding.resetVoltage === 24 &&
        Math.abs(welding.resetPower - 5.28) < 0.001,
      'Welding mode, live calculation, or Reset failed',
      welding
    );
    await evaluate(send, `(() => {
      byId('operationMode').value = 'machining';
      byId('operationMode').dispatchEvent(new Event('change', {bubbles: true}));
      byId('uploadWorkpiece').click();
    })()`);
    const emptyImportStatus = await evaluate(send, "byId('robotStatusText').textContent");
    assert(emptyImportStatus.includes('Choose a STEP'), 'Import button did not handle an empty selection', emptyImportStatus);

    await evaluate(send, `(() => {
      byId('pathPoints').value = 8;
      byId('pathPoints').dispatchEvent(new Event('input', {bubbles: true}));
      byId('pathPasses').value = 2;
      byId('pathPasses').dispatchEvent(new Event('input', {bubbles: true}));
      byId('computeRobot').click();
    })()`);
    await waitForEvaluation(
      send,
      "!byId('computeRobot').disabled && !state.dirty && state.robotFrames.length === 8",
      'Compute Robot Program button did not finish a live IK solve.'
    );

    const initialHomePlayback = await jsonEvaluate(send, `({
      home: state.homeJointsDeg,
      processFrames: state.robotFrames.length,
      playbackFrames: state.playbackFrames.length,
      animationFrames: state.figureFrameCount,
      first: state.playbackFrames[0],
      last: state.playbackFrames.at(-1),
      metrics: state.metrics
    })`);
    assert(
      JSON.stringify(initialHomePlayback.home) === JSON.stringify([0, -90, 90, 0, 0, 200]) &&
        initialHomePlayback.processFrames === 8 &&
        initialHomePlayback.playbackFrames === initialHomePlayback.animationFrames &&
        initialHomePlayback.playbackFrames > initialHomePlayback.processFrames &&
        initialHomePlayback.first.phase === 'home_start' &&
        initialHomePlayback.last.phase === 'home_end' &&
        Math.abs(initialHomePlayback.first.q_deg[5] - 200) < 0.001 &&
        Math.abs(initialHomePlayback.last.q_deg[5] - 200) < 0.001 &&
        initialHomePlayback.metrics.program_poses === 8 &&
        initialHomePlayback.metrics.ik_poses === 8,
      'Computed playback did not bracket the eight process poses with exact Home frames',
      initialHomePlayback
    );

    const beforeManualPose = await jsonEvaluate(send, `(() => {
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
      return {
        firstPose: [...state.program[0].pose],
        firstJoints: [...state.robotFrames[0].q_deg],
        robotFrameCount: state.robotFrames.length,
        workpieceFrame: [...state.workpieceFrame],
        tcpFromFlange: [...state.tcpFromFlange],
        homeJointsDeg: [...state.homeJointsDeg],
        homeInputs: readValues(homeJointInputs),
        playbackFrameCount: state.playbackFrames.length,
        revision: state.programRevision
      };
    })()`);
    await evaluate(send, `(() => {
      byId('workpieceX').value = 975;
      byId('workpieceX').dispatchEvent(new Event('input', {bubbles: true}));
      byId('workpieceC').value = 5;
      byId('workpieceC').dispatchEvent(new Event('change', {bubbles: true}));
    })()`);
    await evaluate(send, `(() => {
      byId('tcpX').value = 315;
      byId('tcpX').dispatchEvent(new Event('input', {bubbles: true}));
      byId('tcpB').value = -88;
      byId('tcpB').dispatchEvent(new Event('change', {bubbles: true}));
      byId('homeJ1').value = 10;
      byId('homeJ1').dispatchEvent(new Event('input', {bubbles: true}));
    })()`);
    await new Promise((resolve) => setTimeout(resolve, 900));
    const dirtyPose = await jsonEvaluate(send, `({
      requests: window.__manualComputeRequests,
      dirty: state.dirty,
      computeInFlight: state.computeInFlight,
      revision: state.programRevision,
      workpieceFrame: state.workpieceFrame,
      tcpFromFlange: state.tcpFromFlange,
      homeJointsDeg: state.homeJointsDeg,
      homeInputs: readValues(homeJointInputs),
      playbackFrameCount: state.playbackFrames.length,
      firstJoints: state.robotFrames[0].q_deg,
      robotFrameCount: state.robotFrames.length,
      workpieceXInput: Number(byId('workpieceX').value),
      tcpXInput: Number(byId('tcpX').value),
      status: byId('robotStatusText').textContent
    })`);
    assert(
      dirtyPose.requests.cad === 0 && dirtyPose.requests.ik === 0 &&
        dirtyPose.dirty && !dirtyPose.computeInFlight &&
        dirtyPose.revision > beforeManualPose.revision &&
        dirtyPose.workpieceXInput === 975 && dirtyPose.tcpXInput === 315 &&
        dirtyPose.homeInputs[0] === 10 && dirtyPose.homeInputs[5] === 200 &&
        JSON.stringify(dirtyPose.homeJointsDeg) === JSON.stringify(beforeManualPose.homeJointsDeg) &&
        JSON.stringify(dirtyPose.workpieceFrame) === JSON.stringify(beforeManualPose.workpieceFrame) &&
        JSON.stringify(dirtyPose.tcpFromFlange) === JSON.stringify(beforeManualPose.tcpFromFlange) &&
        JSON.stringify(dirtyPose.firstJoints) === JSON.stringify(beforeManualPose.firstJoints) &&
        dirtyPose.robotFrameCount === beforeManualPose.robotFrameCount &&
        dirtyPose.playbackFrameCount === beforeManualPose.playbackFrameCount &&
        dirtyPose.status.includes('Press Compute'),
      'Pose edits should only mark the solved program stale',
      {beforeManualPose, dirtyPose}
    );

    await evaluate(send, "byId('computeRobot').click()");
    await waitForEvaluation(
      send,
      "!state.computeInFlight && !state.dirty && Math.abs(state.workpieceFrame[0] - 975) < 0.001 && " +
        "Math.abs(state.workpieceFrame[5] - 5) < 0.001 && Math.abs(state.tcpFromFlange[0] - 315) < 0.001 && " +
        "Math.abs(state.tcpFromFlange[4] + 88) < 0.01",
      'Explicit Compute did not apply the edited workpiece and TCP poses.'
    );
    const manualPose = await jsonEvaluate(send, `(() => {
      const result = {
        requests: window.__manualComputeRequests,
        workpieceFrame: state.workpieceFrame,
        tcpFromFlange: state.tcpFromFlange,
        homeJointsDeg: state.homeJointsDeg,
        playbackFrames: state.playbackFrames,
        firstJoints: state.robotFrames[0].q_deg,
        robotFrameCount: state.robotFrames.length,
        programPoses: state.metrics?.program_poses,
        ikPoses: state.metrics?.ik_poses,
        dirty: state.dirty,
        status: byId('robotStatusText').textContent
      };
      window.fetch = window.__manualComputeOriginalFetch;
      delete window.__manualComputeOriginalFetch;
      return result;
    })()`);
    assert(
      manualPose.requests.cad === 0 && manualPose.requests.ik === 1 && !manualPose.dirty &&
        JSON.stringify(manualPose.requests.homeJoints) === JSON.stringify([10, -90, 90, 0, 0, 200]) &&
        JSON.stringify(manualPose.homeJointsDeg) === JSON.stringify(manualPose.requests.homeJoints) &&
        manualPose.playbackFrames[0].phase === 'home_start' &&
        manualPose.playbackFrames.at(-1).phase === 'home_end' &&
        Math.abs(manualPose.playbackFrames[0].q_deg[5] - 200) < 0.001 &&
        Math.abs(manualPose.playbackFrames.at(-1).q_deg[5] - 200) < 0.001 &&
        manualPose.robotFrameCount === 8 && manualPose.programPoses === 8 && manualPose.ikPoses === 8 &&
        manualPose.firstJoints.some(
          (value, index) => Math.abs(value - beforeManualPose.firstJoints[index]) > 0.1
        ) &&
        manualPose.status.includes('Robot program ready'),
      'One Compute click should perform exactly one updated IK solve',
      manualPose
    );

    const cameraResult = await jsonEvaluate(send, `(async () => {
      const clickCamera = async (name) => {
        document.querySelector('[data-camera="' + name + '"]').click();
        await new Promise((resolve) => setTimeout(resolve, 150));
        return cadViewer.camera.position.clone().sub(cadViewer.orbitControls.target).normalize().toArray();
      };
      return {front: await clickCamera('front'), top: await clickCamera('top'), iso: await clickCamera('iso')};
    })()`);
    assert(
      cameraResult.front[1] < -0.95 && cameraResult.top[2] > 0.99 && cameraResult.iso[0] > 0.5,
      'Camera buttons failed',
      cameraResult
    );
    await evaluate(send, "document.querySelector('[data-camera=\"fit\"]').click()");

    const tabs = await evaluate(send, `(async () => {
      const names = ['program', 'joints', 'frames', 'messages'];
      const active = [];
      for (const name of names) {
        document.querySelector('[data-tab="' + name + '"]').click();
        active.push(document.querySelector('.tab-panel.active')?.id);
      }
      document.querySelector('[data-tab="program"]').click();
      return active;
    })()`);
    assert(
      JSON.stringify(tabs) === JSON.stringify(['programTab', 'jointsTab', 'framesTab', 'messagesTab']),
      'Diagnostic tabs failed',
      tabs
    );

    await evaluate(send, "byId('nextFrame').click()");
    await waitForEvaluation(send, 'state.playIndex === 1', 'Next-frame button failed.');
    await evaluate(send, "byId('lastFrame').click()");
    await waitForEvaluation(send, 'state.playIndex === state.figureFrameCount - 1', 'Last-frame button failed.');
    await evaluate(send, "byId('previousFrame').click()");
    await waitForEvaluation(send, 'state.playIndex === state.figureFrameCount - 2', 'Previous-frame button failed.');
    await evaluate(send, "byId('firstFrame').click()");
    await waitForEvaluation(send, 'state.playIndex === 0', 'First-frame button failed.');
    await evaluate(send, `(() => {
      byId('timeline').value = 12;
      byId('timeline').dispatchEvent(new Event('input', {bubbles: true}));
    })()`);
    await waitForEvaluation(send, 'state.playIndex === 12', 'Timeline control failed.');
    await evaluate(send, `(() => {
      byId('playbackSpeed').value = '2';
      byId('playPath').click();
    })()`);
    await waitForEvaluation(send, 'state.playing && state.playIndex > 12', 'Play button failed.');
    await evaluate(send, "byId('playPath').click()");
    await waitForEvaluation(send, "!state.playing && byId('playPath').textContent === 'Play'", 'Pause button failed.');
    await evaluate(send, `(() => { byId('playPath').click(); byId('stopPath').click(); })()`);
    await waitForEvaluation(send, '!state.playing && state.playIndex === 0', 'Stop button failed.');

    const homeReadout = await jsonEvaluate(send, `(async () => {
      await goToFrame(0);
      const first = {
        phase: state.playbackFrames[state.playIndex].phase,
        joints: Array.from({length: 6}, (_unused, index) => Number(byId('joint' + (index + 1)).textContent))
      };
      await goToFrame(state.figureFrameCount - 1);
      const last = {
        phase: state.playbackFrames[state.playIndex].phase,
        joints: Array.from({length: 6}, (_unused, index) => Number(byId('joint' + (index + 1)).textContent))
      };
      await goToFrame(0);
      return {
        first,
        last,
        phases: [...new Set(state.playbackFrames.map((frame) => frame.phase))],
        processRows: document.querySelectorAll('#programBody tr').length
      };
    })()`);
    assert(
      homeReadout.first.phase === 'home_start' && homeReadout.last.phase === 'home_end' &&
        JSON.stringify(homeReadout.first.joints) === JSON.stringify([10, -90, 90, 0, 0, 200]) &&
        JSON.stringify(homeReadout.last.joints) === JSON.stringify(homeReadout.first.joints) &&
        ['home_start', 'approach', 'process', 'return', 'home_end']
          .every((phase) => homeReadout.phases.includes(phase)) &&
        homeReadout.processRows === 8,
      'Timeline readouts or motion phases did not preserve Home -> process -> Home',
      homeReadout
    );

    const csvPath = path.join(downloadPath, 'KR10_machining_program.csv');
    const jsonPath = path.join(downloadPath, 'KR10_machining_project.json');
    await evaluate(send, "byId('exportCsv').click()");
    await waitForFile(csvPath);
    await evaluate(send, "byId('exportJson').click()");
    await waitForFile(jsonPath);
    const csv = fs.readFileSync(csvPath, 'utf8');
    const project = JSON.parse(fs.readFileSync(jsonPath, 'utf8'));
    assert(
      csv.startsWith('"MotionPhase","ProgramPoint","X","Y","Z","A","B","C","J1","J2","J3","J4","J5","J6"') &&
        csv.includes('"home_start","HOME START"') &&
        csv.includes('"home_end","HOME END"') &&
        csv.trim().split(/\r?\n/).length === 11,
      'CSV export did not contain Home, eight process points, then Home'
    );
    assert(
      project.mode === 'machining' &&
        JSON.stringify(project.home_joints_deg) === JSON.stringify([10, -90, 90, 0, 0, 200]) &&
        project.solved_robot_frames.length === 8 &&
        project.executable_robot_frames.length === 10 &&
        project.executable_robot_frames[0].phase === 'home_start' &&
        project.executable_robot_frames.at(-1).phase === 'home_end' &&
        project.playback_frames.length === initialHomePlayback.playbackFrames &&
        project.playback_frames[0].phase === 'home_start' &&
        project.playback_frames.at(-1).phase === 'home_end' &&
        Math.abs(project.playback_frames[0].q_deg[5] - 200) < 0.001 &&
        Math.abs(project.playback_frames.at(-1).q_deg[5] - 200) < 0.001,
      'JSON export did not preserve process counts and Home playback',
      project
    );

    for (const [checkboxId, traceKind] of [
      ['showFrames', 'frame'],
      ['showToolpath', 'path'],
      ['showStock', 'stock']
    ]) {
      const visibility = await jsonEvaluate(send, `(async () => {
        const checkbox = byId('${checkboxId}');
        checkbox.checked = false;
        checkbox.dispatchEvent(new Event('change', {bubbles: true}));
        await new Promise((resolve) => setTimeout(resolve, 100));
        const names = byId('realRobotViewer').data.map((trace) => String(trace.name || ''));
        const selected = names.map((name, index) => ({name, index})).filter(({name}) => {
          if ('${traceKind}' === 'frame') return /(^| )([XYZ])$/.test(name);
          if ('${traceKind}' === 'path') return name === 'Surface path' || name.includes('Path point') || name.includes('Target');
          return name.startsWith('Stock') || name.startsWith('Workpiece');
        });
        const hidden = selected.length > 0 && selected.every(({index}) => cadViewer.traceObjects[index].visible === false);
        checkbox.checked = true;
        checkbox.dispatchEvent(new Event('change', {bubbles: true}));
        await new Promise((resolve) => setTimeout(resolve, 100));
        const restored = selected.every(({index}) => cadViewer.traceObjects[index].visible === true);
        return {count: selected.length, hidden, restored};
      })()`);
      assert(visibility.count > 0 && visibility.hidden && visibility.restored, `${checkboxId} visibility control failed`, visibility);
    }

    await evaluate(send, `(() => {
      document.querySelector('[data-tab="messages"]').click();
      byId('clearMessages').click();
    })()`);
    const clearedMessages = await jsonEvaluate(send, `({stateCount: state.messages.length, domCount: byId('messageList').children.length})`);
    assert(clearedMessages.stateCount === 0 && clearedMessages.domCount === 0, 'Clear Messages failed', clearedMessages);

    await evaluate(send, "byId('resetSimulation').click()");
    const reset = await jsonEvaluate(send, `({
      robotFrames: state.robotFrames.length,
      playbackFrames: state.playbackFrames.length,
      homeState: state.homeJointsDeg,
      homeInputs: readValues(homeJointInputs),
      figureFrames: state.figureFrameCount,
      timelineDisabled: byId('timeline').disabled,
      pathPoints: Number(byId('pathPoints').value),
      viewerTraces: byId('realRobotViewer').data?.length || 0,
      placeholder: Boolean(byId('realRobotViewer').querySelector('.viewer-placeholder'))
    })`);
    assert(
      reset.robotFrames === 0 && reset.playbackFrames === 0 && reset.homeState === null &&
        JSON.stringify(reset.homeInputs) === JSON.stringify([0, -90, 90, 0, 0, 0]) &&
        reset.figureFrames === 0 && reset.timelineDisabled &&
        reset.pathPoints === 90 && reset.viewerTraces === 0 && reset.placeholder,
      'Reset Simulation left stale state or geometry',
      reset
    );

    assert(diagnostics.exceptions.length === 0, 'Browser runtime exceptions occurred', diagnostics.exceptions);
    assert(diagnostics.consoleErrors.length === 0, 'Browser console errors occurred', diagnostics.consoleErrors);
    assert(diagnostics.failedRequests.length === 0, 'Browser network requests failed', diagnostics.failedRequests);

    console.log(JSON.stringify({
      controls: requiredControls.length,
      calculator,
      welding,
      manualPose,
      solvedFrames: project.solved_robot_frames.length,
      downloads: [path.basename(csvPath), path.basename(jsonPath)],
      reset,
      diagnostics
    }));
    socket.close();
  } finally {
    edge.kill();
  }
}

main().catch((error) => {
  console.error(error.stack || error);
  process.exitCode = 1;
});
