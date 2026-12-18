// Connect the phone test panels to scenario controls, status updates and camera preview.
const $ = (id) => document.getElementById(id);
const MOTION_SCENARIOS = new Set(['box_stop', 'person_entry', 'auto_detour', 'long_mapping']);
const SCENARIO_HINTS = {
  precheck: 'Checks sensor and localization inputs and starting clearance without moving.',
  box_stop: 'Let the rover move at least 0.15 m before introducing the box from the side. Keep people out of the rover’s path.',
  person_entry: 'Use a substitute target first. After the rover starts, bring the target into the zone from the side.',
  auto_detour: 'Use a stationary box with room to go around it. After 30 s in HOLD, the guard can allow Nav2 to try a detour.',
  long_mapping: 'Drives forward at 0.08 m/s and maps until you press stop. The map is saved on stop.',
};

const connection = $('connection');
const guardBox = document.querySelector('.guard-box');
const guardState = $('guard-state');
const guardDetail = $('guard-detail');
const guardMessage = $('guard-message');
const notice = $('notice');
const scenarioValue = $('scenario');
const phaseValue = $('phase');
const poseValue = $('pose');
const batteryValue = $('battery');
const scenarioButtons = [...document.querySelectorAll('[data-scenario]')];
const armPanel = $('arm-panel');
const countdown = $('countdown');
const releaseButton = $('release');
const runPanel = $('run-panel');
const runTitle = $('run-title');
const runDetail = $('run-detail');
const runDirectory = $('run-dir');
const stopRunButton = $('stop-run');
const mapCanvas = $('map');
const mapContext = mapCanvas.getContext('2d');
const cameraImage = $('camera-stream');
const cameraPlaceholder = $('camera-placeholder');
const cameraStatus = $('camera-status');
const logElement = $('log');
const resultStatus = $('result-status');
const lastResult = $('last-result');
const precheckResult = $('precheck-result');
const scenarioNote = $('scenario-note');

let currentStatus = null;
let currentRobotState = null;
let lastResultKey = '';
let cameraActive = false;
let cameraGeneration = null;
let mapView = null;

// Append a diagnostic message to the phone test log.
function log(message) {
  const row = document.createElement('div');
  row.textContent = `${new Date().toLocaleTimeString()}  ${message}`;
  logElement.prepend(row);
  while (logElement.children.length > 120) logElement.lastChild.remove();
}

// Read a JSON response and surface HTTP errors.
async function fetchJson(path, options = {}) {
  const response = await fetch(path, { cache: 'no-store', ...options });
  if (!response.ok) {
    let detail = `HTTP ${response.status}`;
    try {
      const body = await response.json();
      if (body.detail) detail = body.detail;
    } catch (error) { /* keep the status text */ }
    throw new Error(detail);
  }
  return response.json();
}

// Send a test action with a JSON body.
function postJson(path, payload = {}) {
  return fetchJson(path, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(payload),
  });
}

let lastGuardState = null;

// Display the latest obstacle guard information.
function setGuard(data) {
  const state = data.available ? data.state : 'UNAVAILABLE';
  const previous = lastGuardState;
  lastGuardState = state;
  const label = data.available
    ? (state === 'HOLD' ? 'OBSTACLE AHEAD'
      : state === 'DETOUR' ? 'PLANNING DETOUR'
        : state === 'CLEAR' && (previous === 'HOLD' || previous === 'DETOUR')
          ? 'CLEAR — RESUMING' : state)
    : 'UNAVAILABLE';
  guardState.textContent = label;
  guardBox.className = `guard-box ${String(state).toLowerCase()}`;
  guardMessage.textContent = '';
  if (!data.available) {
    guardDetail.textContent = 'Guard status is stale or the guard is not running';
    guardMessage.textContent = 'Forward guard status is unavailable.';
    return;
  }
  const nearest = Number.isFinite(data.nearest_m) ? `${data.nearest_m.toFixed(2)} m` : '--';
  const parts = [`${data.points} points`, `nearest ${nearest}`];
  if (data.state === 'HOLD') parts.push(`held ${Math.round(data.hold_s)} s`);
  if (data.detour_attempts) parts.push(`detour attempts ${data.detour_attempts}`);
  if (data.detour_blocked) parts.push('detour failed; holding');
  if (data.nav_active) parts.push('Nav2 active');
  guardDetail.textContent = parts.join(' · ');
  if (state === 'HOLD') {
    if (data.detour_blocked) {
      guardMessage.textContent = 'Detour failed — holding until the path is clear.';
    } else {
      const remaining = Math.max(0, Math.ceil(30 - Number(data.hold_s || 0)));
      guardMessage.textContent = remaining > 0
        ? `Obstacle ahead — temporary stop. Detour planning starts in ${remaining} s.`
        : 'Obstacle persists — planning a detour.';
    }
  } else if (state === 'DETOUR') {
    guardMessage.textContent = 'Obstacle persisted for 30 s — Nav2 is planning a detour.';
  } else if (state === 'CLEAR' && (previous === 'HOLD' || previous === 'DETOUR')) {
    guardMessage.textContent = 'Obstacle cleared — resuming the original goal.';
  }
}

// Present the outcome of a completed test.
function showResult(result) {
  if (!result) return;
  const status = String(result.status || '').toUpperCase();
  const statusClass = result.status === 'pass' ? 'result-pass' : 'result-fail';
  if (result.scenario === 'precheck') {
    const message = `${status} · ${result.reason}`;
    if (precheckResult.textContent !== message) {
      precheckResult.textContent = message;
      precheckResult.className = statusClass;
    }
  }
  const key = `${result.directory}|${result.status}|${result.ended_at}`;
  if (key === lastResultKey) return;
  lastResultKey = key;
  resultStatus.textContent = status;
  resultStatus.className = statusClass;
  lastResult.textContent = JSON.stringify(result, null, 2);
}

// Update scenario readiness and release controls.
function updateArmPanel(data) {
  if (data.pending && !data.run) {
    armPanel.hidden = false;
    const remaining = Math.max(0, Math.ceil(data.pending.release_in_s));
    countdown.textContent = data.pending.ready ? 'READY' : String(remaining);
    releaseButton.disabled = !data.pending.ready;
    $('arm-message').textContent = data.pending.ready ?
      'Countdown finished. Press Allow release only if the cable is unplugged.' :
      'Release stays locked until the countdown reaches zero.';
    scenarioNote.textContent = `${data.pending.label}: unplug the LAN cable now.`;
  } else {
    armPanel.hidden = true;
    releaseButton.disabled = true;
  }
}

// Show progress for the current scenario.
function updateRunPanel(data) {
  if (data.run) {
    runPanel.hidden = false;
    runTitle.textContent = data.run.label;
    runDetail.textContent = `${data.run.phase} · ${data.run.elapsed_s.toFixed(1)} s · ` +
      `travel ${data.run.travel_m.toFixed(2)} m · nav ${data.run.nav_status}` +
      `${data.run.hold_seen ? ' · hold seen' : ''}${data.run.detour_seen ? ' · detour seen' : ''}`;
    runDirectory.textContent = data.run.directory;
    stopRunButton.textContent = data.run.scenario === 'long_mapping' ?
      'Stop and save map' : 'Stop test';
  } else {
    runPanel.hidden = true;
    runDirectory.textContent = 'No active run';
  }
}

// Read test state and refresh the related panels.
async function refreshStatus() {
  try {
    const data = await fetchJson('/api/test/status');
    currentStatus = data;
    connection.textContent = 'Connected';
    connection.classList.add('online');
    setGuard(data.guard);
    $('profile-note').textContent = `Nav2 profile: ${data.nav_profile || 'unknown'}`;
    scenarioValue.textContent = data.run ? data.run.label :
      (data.pending ? 'Awaiting release' : 'Idle');
    phaseValue.textContent = data.run ? `${data.run.phase} · ${data.run.elapsed_s.toFixed(1)} s` :
      (data.pending ? 'Countdown' : '--');
    if (data.pose) {
      poseValue.textContent = `${data.pose.x.toFixed(2)}, ${data.pose.y.toFixed(2)} m`;
    }
    updateArmPanel(data);
    updateRunPanel(data);
    if (data.last_result) showResult(data.last_result);
    const busy = Boolean(data.run || data.pending);
    for (const button of scenarioButtons) {
      button.disabled = busy && button.dataset.scenario !== 'precheck';
      if (button.dataset.scenario === 'precheck') button.disabled = Boolean(data.run || data.pending);
    }

  } catch (error) {
    connection.textContent = 'Disconnected';
    connection.classList.remove('online');
  }
}

// Draw the map and test position overlays.
function drawMap() {
  const rect = mapCanvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  mapCanvas.width = Math.max(1, Math.round(rect.width * dpr));
  mapCanvas.height = Math.max(1, Math.round(rect.height * dpr));
  mapContext.setTransform(dpr, 0, 0, dpr, 0, 0);
  mapContext.clearRect(0, 0, rect.width, rect.height);
  mapView = null;
  if (!currentRobotState?.map) return;
  const grid = currentRobotState.map;
  const scale = Math.min(rect.width / grid.width, rect.height / grid.height);
  const left = (rect.width - grid.width * scale) / 2;
  const top = (rect.height - grid.height * scale) / 2;
  mapView = { left, top, scale };
  const image = document.createElement('canvas');
  image.width = grid.width;
  image.height = grid.height;
  const imageContext = image.getContext('2d');
  const pixels = imageContext.createImageData(grid.width, grid.height);
  for (let y = 0; y < grid.height; y += 1) {
    for (let x = 0; x < grid.width; x += 1) {
      const value = grid.data[y * grid.width + x];
      const offset = ((grid.height - 1 - y) * grid.width + x) * 4;
      const rgb = value < 0 ? [23, 46, 59] : value >= 65 ? [169, 190, 196] : [50, 98, 109];
      pixels.data.set([...rgb, 255], offset);
    }
  }
  imageContext.putImageData(pixels, 0, 0);
  mapContext.imageSmoothingEnabled = false;
  mapContext.drawImage(image, left, top, grid.width * scale, grid.height * scale);
  if (!currentRobotState.pose) return;
  const pose = currentRobotState.pose;
  const dx = pose.x - grid.origin.x;
  const dy = pose.y - grid.origin.y;
  const yaw = grid.origin.yaw;
  const gx = (Math.cos(yaw) * dx + Math.sin(yaw) * dy) / grid.resolution;
  const gy = (-Math.sin(yaw) * dx + Math.cos(yaw) * dy) / grid.resolution;
  const px = left + gx * scale;
  const py = top + (grid.height - gy) * scale;
  mapContext.strokeStyle = '#8af3d7';
  mapContext.lineWidth = 2;
  mapContext.beginPath();
  mapContext.arc(px, py, 8, 0, Math.PI * 2);
  mapContext.stroke();
  const angle = pose.yaw - grid.origin.yaw;
  mapContext.beginPath();
  mapContext.moveTo(px, py);
  mapContext.lineTo(px + Math.cos(angle) * 15, py - Math.sin(angle) * 15);
  mapContext.stroke();
}

// Fetch the latest robot snapshot for the test display.
async function refreshRobotState() {
  try {
    currentRobotState = await fetchJson('/api/robot/state');
    const battery = currentRobotState.battery;
    batteryValue.textContent = battery?.status === 'valid' ?
      `${battery.voltage_v.toFixed(2)} V` :
      (Number.isFinite(currentRobotState.battery_percent) ?
        `${Math.round(currentRobotState.battery_percent)}%` : 'Unavailable');
    if (!currentStatus?.pose && currentRobotState.pose) {
      poseValue.textContent = `${currentRobotState.pose.x.toFixed(2)}, ` +
        `${currentRobotState.pose.y.toFixed(2)} m`;
    }
    $('map-info').textContent = currentRobotState.map ?
      `${currentRobotState.map.width} × ${currentRobotState.map.height} · ` +
      `${currentRobotState.map.resolution.toFixed(3)} m/cell` : 'Waiting for /map';
    drawMap();
  } catch (error) {
    batteryValue.textContent = 'Unavailable';
  }
}

// Update the camera element when the active stream changes.
function setCameraActive(active, generation = null) {
  if (active === cameraActive && (!active || generation === cameraGeneration)) return;
  cameraActive = active;
  cameraGeneration = generation;
  cameraImage.hidden = !active;
  cameraPlaceholder.hidden = active;
  if (active) cameraImage.src = `/api/robot/camera/stream?generation=${generation}&t=${Date.now()}`;
  else cameraImage.removeAttribute('src');
}

// Check camera availability and refresh the preview.
async function refreshCamera() {
  try {
    const status = await fetchJson('/api/robot/camera/status');
    setCameraActive(status.available, status.generation);
    cameraStatus.textContent = status.available ? 'Live' : 'Camera unavailable';
  } catch (error) {
    setCameraActive(false);
    cameraStatus.textContent = 'Camera unavailable';
  }
}

cameraImage.addEventListener('error', () => {
  setCameraActive(false);
  cameraStatus.textContent = 'Camera stream unavailable';
});

for (const button of scenarioButtons) {
  button.addEventListener('click', async () => {
    const scenario = button.dataset.scenario;
    scenarioNote.textContent = SCENARIO_HINTS[scenario] || '';
    try {
      if (scenario === 'precheck') {
        precheckResult.textContent = 'Checking start position…';
        precheckResult.className = '';
        const result = await postJson('/api/test/precheck');
        log(`Precheck started in ${result.directory}`);
      } else {
        await postJson('/api/test/arm', { scenario, countdown_s: 60 });
        log(`Armed ${scenario}. Unplug the LAN cable; release is manual.`);
      }
      await refreshStatus();
    } catch (error) {
      log(`Request rejected: ${error.message}`);
      scenarioNote.textContent = error.message;
    }
  });
}

releaseButton.addEventListener('click', async () => {
  releaseButton.disabled = true;
  try {
    const result = await postJson('/api/test/release');
    log(`Released ${result.scenario}; the scenario is starting.`);
    notice.textContent = 'The test is running. Use the emergency stop button at any time.';
    await refreshStatus();
  } catch (error) {
    log(`Release rejected: ${error.message}`);
    await refreshStatus();
  }
});

$('cancel-arm').addEventListener('click', async () => {
  try {
    await postJson('/api/test/stop');
    log('Release cancelled; nothing was started.');
    notice.textContent = 'Motion tests only start after the countdown and an explicit release. Unplug the network cable first.';
    await refreshStatus();
  } catch (error) {
    log(`Cancel failed: ${error.message}`);
  }
});

stopRunButton.addEventListener('click', async () => {
  try {
    const result = await postJson('/api/test/stop');
    log(`Run stopped: ${result.status}${result.reason ? ` · ${result.reason}` : ''}`);
    if (result.map) {
      log(result.map.ok ? `Map saved: ${result.map.directory}` :
        `Map save failed: ${result.map.error}`);
    }
    await refreshStatus();
  } catch (error) {
    log(`Stop failed: ${error.message}`);
  }
});

$('save-map').addEventListener('click', async () => {
  try {
    const result = await postJson('/api/test/map/save');
    log(result.ok ? `Map saved: ${result.directory}` : `Map save failed: ${result.error}`);
  } catch (error) {
    log(`Map save failed: ${error.message}`);
  }
});

$('estop').addEventListener('click', async () => {
  try {
    const result = await postJson('/api/test/estop');
    log(`EMERGENCY STOP requested · ${result.service?.message || 'no service response'}`);
    notice.textContent = 'Emergency stop latched. Reset only after the area is safe.';
    await refreshStatus();
  } catch (error) {
    log(`Emergency stop request failed: ${error.message}`);
  }
});

$('reset-estop').addEventListener('click', async () => {
  try {
    const result = await postJson('/api/test/reset_estop');
    log(`Stop reset · ${result.service?.message || 'no service response'}`);
  } catch (error) {
    log(`Reset failed: ${error.message}`);
  }
});

window.addEventListener('resize', drawMap);
refreshStatus();
refreshRobotState();
refreshCamera();
setInterval(refreshStatus, 500);
setInterval(refreshRobotState, 2000);
setInterval(refreshCamera, 2000);
