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
        "typeof Plotly !== 'undefined'",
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
          animationFrames: state.figureFrameCount,
          traces: document.getElementById('realRobotViewer').data?.length || 0,
          status: document.getElementById('robotStatusText').textContent,
          timelineMax: document.getElementById('timeline').max,
          programRows: document.querySelectorAll('#programBody tr').length,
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
      result.animationFrames < 12 ||
      result.traces < 1 ||
      result.programRows !== 12 ||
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
      "state.workpieceFilename === 'Adapter.stl' && state.dirty === false && state.robotFrames.length > 1",
      'Adapter STL did not finish importing and computing.'
    );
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
      importedResult.robotFrames < 2 ||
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
      expression:
        "document.getElementById('operationMode').value='welding';" +
        "document.getElementById('operationMode').dispatchEvent(new Event('change'));",
      awaitPromise: true
    });
    await send('Runtime.evaluate', {
      expression: 'computeRobotProgram()',
      awaitPromise: true,
      returnByValue: true
    });
    const weldingEvaluation = await send('Runtime.evaluate', {
      expression: `JSON.stringify({
        mode: state.mode,
        robotFrames: state.robotFrames.length,
        machiningTool: document.getElementById('realRobotViewer').data
          ?.some((trace) => trace.name === 'machining_tool') || false,
        weldingTorch: document.getElementById('realRobotViewer').data
          ?.some((trace) => trace.name === 'fronius_mtb500i') || false,
        workpieceTrace: document.getElementById('realRobotViewer').data
          ?.some((trace) => String(trace.name).startsWith('Workpiece') && String(trace.name).includes('Adapter.stl')) || false,
        machiningPanels: document.querySelectorAll('[data-mode-panel="machining"]:not([hidden])').length,
        weldingPanels: document.querySelectorAll('[data-mode-panel="welding"]:not([hidden])').length,
        heatInput: Number(document.getElementById('heatInput').textContent),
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
        tcpInputs: tcpPoseInputs.filter((input) => input.offsetParent !== null).length
      })`,
      returnByValue: true
    });
    const mobileResult = JSON.parse(mobileEvaluation.result.value);
    if (
      mobileResult.bodyScrollWidth !== mobileResult.bodyClientWidth ||
      mobileResult.modeSelectorVisible !== true ||
      mobileResult.workpieceInputVisible !== true ||
      mobileResult.tcpInputs !== 6
    ) {
      throw new Error(`Mobile browser smoke test failed: ${JSON.stringify(mobileResult)}`);
    }
    const mobileScreenshot = await send('Page.captureScreenshot', {format: 'png', fromSurface: true});
    const mobileScreenshotPath = path.join(os.tmpdir(), 'cnc_workstation_mobile.png');
    fs.writeFileSync(mobileScreenshotPath, Buffer.from(mobileScreenshot.data, 'base64'));

    console.log(JSON.stringify({machining: result, imported: importedResult, welding: weldingResult}));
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
