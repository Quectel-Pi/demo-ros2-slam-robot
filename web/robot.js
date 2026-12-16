// Display live robot telemetry, scans and the navigation controls available to this page.
const canvas = document.getElementById('map');
const ctx = canvas.getContext('2d');
const connection = document.getElementById('connection');
const cameraImage = document.getElementById('camera-stream');
const cameraPlaceholder = document.getElementById('camera-placeholder');
const cameraStatus = document.getElementById('camera-status');
const scanCanvas = document.getElementById('scan-view');
const traceCanvas = document.getElementById('trace-view');
let currentState = null;
let selectedTarget = null;
let mapView = null;
let clientId = null;
let navigationEnabled = false;
let explorationEnabled = false;
let corridorEnabled = false;
let corridorPrecheckOnly = false;
let cameraActive = false;
let cameraGeneration = null;
let laserState = null;
let laserPending = false;

// Attach or detach the camera feed for the current stream generation.
function setCameraActive(active, generation = null) {
  if (active === cameraActive && (!active || generation === cameraGeneration)) return;
  cameraActive = active;
  cameraGeneration = generation;
  cameraImage.hidden = !active;
  cameraPlaceholder.hidden = active;
  if (active) cameraImage.src = `/api/robot/camera/stream?generation=${generation}&t=${Date.now()}`;
  else cameraImage.removeAttribute('src');
}

// Poll camera availability and update the preview.
async function refreshCamera() {
  try {
    const response = await fetch('/api/robot/camera/status', { cache: 'no-store' });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    const status = await response.json();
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

// Enable page actions according to current robot capabilities and state.
function updateButtons() {
  if (!navigationEnabled && !explorationEnabled) return;
  const status = currentState?.navigation.status;
  const active = ['requested', 'accepted', 'executing', 'cancel_requested'].includes(status);
  const explorationStatus = currentState?.exploration?.status;
  const explorationRunning = ['selecting', 'goal_in_flight', 'cancelling', 'returning', 'settling', 'saving']
    .includes(explorationStatus);
  const explorationActive = explorationRunning || explorationStatus === 'paused';
  document.getElementById('send-goal').disabled = !clientId || !selectedTarget ||
    !currentState?.pose || active || explorationActive;
  document.getElementById('cancel-goal').disabled = !clientId || !active ||
    status === 'cancel_requested';
  if (explorationEnabled) {
    document.getElementById('exploration-start').disabled = !clientId || active ||
      !currentState?.pose || !currentState?.map ||
      explorationRunning;
    document.getElementById('exploration-start').textContent = explorationStatus === 'paused' ?
      'Resume exploration' : 'Start exploration';
    document.getElementById('exploration-pause').disabled = !clientId ||
      !['selecting', 'goal_in_flight'].includes(explorationStatus);
    document.getElementById('exploration-stop').disabled = !clientId ||
      !explorationActive;
  }
  if (corridorEnabled) {
    const exploration = currentState?.exploration;
    const corridor = exploration?.corridor;
    const phase = corridor?.phase;
    document.getElementById('exploration-precheck').disabled = !clientId || active ||
      !['idle', 'fault', 'prechecked'].includes(phase) ||
      explorationRunning;
    document.getElementById('exploration-release').disabled = corridorPrecheckOnly || !clientId || phase !== 'prechecked';
    document.getElementById('exploration-confirm_detour').disabled = corridorPrecheckOnly || !clientId ||
      phase !== 'awaiting_confirmation' || corridor.route_revision == null;
    document.getElementById('exploration-stop').disabled = !clientId ||
      (!explorationActive && phase !== 'prechecked');
    const messages = {
      idle: corridorPrecheckOnly ? 'Run Precheck while the rover is stationary.' :
        'Stopped. Run Precheck before allowing release.',
      prechecked: corridorPrecheckOnly ? 'Precheck passed. Motion remains disabled.' :
        'Precheck passed. Confirm that the test area is clear before allowing release.',
      released: ({ returning: 'Returning to the start.', settling: 'Verifying that the rover is stopped.',
        saving: 'Saving the map.' })[explorationStatus] || ({
        corridor_end_observation: 'Approaching the corridor end to look for new routes.',
        waiting_for_map_update: 'Waiting for the updated map.',
      })[exploration?.reason] || 'Exploration released.',
      hold: 'Obstacle detected. Holding position.',
      awaiting_confirmation: corridor?.route ? 'Stopped. Review the orange route before confirming.' :
        'Stopped. Waiting for a safe detour.',
      detour: 'Confirmed detour in progress.',
      fault: `Stopped: ${corridor?.fault || 'safety fault'}.`,
    };
    document.getElementById('corridor-state').textContent = messages[phase] || '';
  }
}

// Draw the received map and robot overlays.
function draw() {
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.max(1, Math.round(rect.width * dpr));
  canvas.height = Math.max(1, Math.round(rect.height * dpr));
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, rect.width, rect.height);
  mapView = null;
  if (!currentState?.map) return;

  const grid = currentState.map;
  const scale = Math.min(rect.width / grid.width, rect.height / grid.height);
  const left = (rect.width - grid.width * scale) / 2;
  const top = (rect.height - grid.height * scale) / 2;
  mapView = { left, top, scale };
  const image = document.createElement('canvas');
  image.width = grid.width;
  image.height = grid.height;
  const imageCtx = image.getContext('2d');
  const pixels = imageCtx.createImageData(grid.width, grid.height);
  for (let y = 0; y < grid.height; y += 1) {
    for (let x = 0; x < grid.width; x += 1) {
      const value = grid.data[y * grid.width + x];
      const offset = ((grid.height - 1 - y) * grid.width + x) * 4;
      const rgb = value < 0 ? [23, 46, 59] : value >= 65 ? [169, 190, 196] : [50, 98, 109];
      pixels.data.set([...rgb, 255], offset);
    }
  }
  imageCtx.putImageData(pixels, 0, 0);
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(image, left, top, grid.width * scale, grid.height * scale);

  // Project a map coordinate onto the canvas.
  function mapPoint(point) {
    const dx = point.x - grid.origin.x;
    const dy = point.y - grid.origin.y;
    const yaw = grid.origin.yaw;
    const gx = (Math.cos(yaw) * dx + Math.sin(yaw) * dy) / grid.resolution;
    const gy = (-Math.sin(yaw) * dx + Math.cos(yaw) * dy) / grid.resolution;
    return [left + gx * scale, top + (grid.height - gy) * scale];
  }
  const route = currentState.exploration?.corridor?.route;
  if (route?.length) {
    ctx.strokeStyle = '#ffcc84';
    ctx.lineWidth = 3;
    ctx.beginPath();
    route.forEach(([routeX, routeY], index) => {
      const [px, py] = mapPoint({ x: routeX, y: routeY });
      if (index === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }
  // Mark a location on the map.
  function marker(point, color, radius) {
    const [px, py] = mapPoint(point);
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(px, py, radius, 0, Math.PI * 2); ctx.stroke();
    return [px, py];
  }
  if (currentState.navigation.target) marker(currentState.navigation.target, '#ffcc84', 7);
  else if (selectedTarget) marker(selectedTarget, '#ffcc84', 7);
  if (currentState.pose) {
    const [px, py] = marker(currentState.pose, '#8af3d7', 8);
    const angle = currentState.pose.yaw - grid.origin.yaw;
    ctx.strokeStyle = '#8af3d7';
    ctx.beginPath(); ctx.moveTo(px, py);
    ctx.lineTo(px + Math.cos(angle) * 15, py - Math.sin(angle) * 15); ctx.stroke();
  }
}

// Prepare a canvas for laser data at the current display size.
function laserCanvas(canvas) {
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.max(1, Math.round(rect.width * dpr));
  canvas.height = Math.max(1, Math.round(rect.height * dpr));
  const context = canvas.getContext('2d');
  context.setTransform(dpr, 0, 0, dpr, 0, 0);
  context.fillStyle = '#0a1b25';
  context.fillRect(0, 0, rect.width, rect.height);
  return { context, width: rect.width, height: rect.height };
}

// Convert laser coordinates to screen coordinates.
function laserPoint(x, y, centerX, centerY, scale) {
  return [centerX - y * scale, centerY - x * scale];
}

// Draw scan returns relative to the sensor view.
function drawLaser() {
  const scan = laserCanvas(scanCanvas);
  const scanCenterX = scan.width / 2;
  const scanCenterY = scan.height / 2;
  const scanScale = Math.min(scan.width, scan.height) * 0.45 / 5;
  scan.context.strokeStyle = '#284753';
  scan.context.lineWidth = 1;
  for (const metres of [1, 3, 5]) {
    scan.context.beginPath();
    scan.context.arc(scanCenterX, scanCenterY, metres * scanScale, 0, Math.PI * 2);
    scan.context.stroke();
  }
  scan.context.fillStyle = '#73d9ce';
  for (const point of laserState?.scan?.points || []) {
    const [x, y] = laserPoint(point.x, point.y, scanCenterX, scanCenterY, scanScale);
    scan.context.fillRect(x - 1.5, y - 1.5, 3, 3);
  }
  scan.context.fillStyle = '#ffcc84';
  scan.context.beginPath();
  scan.context.moveTo(scanCenterX, scanCenterY - 9);
  scan.context.lineTo(scanCenterX - 6, scanCenterY + 7);
  scan.context.lineTo(scanCenterX + 6, scanCenterY + 7);
  scan.context.fill();

  const trace = laserCanvas(traceCanvas);
  const points = laserState?.trajectory || [];
  const pose = laserState?.odometry;
  const start = points[0];
  const radius = start ? Math.max(0.5, ...points.map(point =>
    Math.hypot(point.x - start.x, point.y - start.y))) : 0.5;
  const traceScale = Math.min(trace.width, trace.height) * 0.42 / radius;
  const centerX = trace.width / 2;
  const centerY = trace.height / 2;
  trace.context.strokeStyle = '#284753';
  trace.context.beginPath(); trace.context.moveTo(centerX, 0); trace.context.lineTo(centerX, trace.height);
  trace.context.moveTo(0, centerY); trace.context.lineTo(trace.width, centerY); trace.context.stroke();
  if (start && points.length) {
    trace.context.strokeStyle = '#73d9ce';
    trace.context.lineWidth = 2;
    trace.context.beginPath();
    points.forEach((point, index) => {
      const [x, y] = laserPoint(point.x - start.x, point.y - start.y,
        centerX, centerY, traceScale);
      if (index === 0) trace.context.moveTo(x, y);
      else trace.context.lineTo(x, y);
    });
    if (pose) {
      const [x, y] = laserPoint(pose.x - start.x, pose.y - start.y,
        centerX, centerY, traceScale);
      trace.context.lineTo(x, y);
      trace.context.stroke();
      trace.context.fillStyle = '#ffcc84';
      trace.context.beginPath(); trace.context.arc(x, y, 5, 0, Math.PI * 2); trace.context.fill();
    }
  }
}

// Fetch laser and odometry data for the scan display.
async function refreshLaser() {
  if (laserPending) return;
  laserPending = true;
  try {
    const response = await fetch('/api/robot/lidar', { cache: 'no-store' });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    laserState = await response.json();
    document.getElementById('scan-status').textContent = laserState.scan ?
      `Live · ${laserState.scan.points.length} points` : 'Waiting for /scan';
    document.getElementById('trace-status').textContent = laserState.odometry ?
      'RF2O live' : 'Waiting for /odom_rf2o';
    document.getElementById('trace-position').textContent = laserState.odometry ?
      `RF2O position: X ${laserState.odometry.x.toFixed(2)} m · Y ${laserState.odometry.y.toFixed(2)} m` :
      'RF2O position: --';
  } catch (error) {
    laserState = null;
    document.getElementById('scan-status').textContent = 'Radar unavailable';
    document.getElementById('trace-status').textContent = 'RF2O unavailable';
    document.getElementById('trace-position').textContent = 'RF2O position: --';
  } finally {
    laserPending = false;
    drawLaser();
  }
}

let statePending = false;
// Refresh the robot state and map view.
async function refresh() {
  if (statePending) return;
  statePending = true;
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 2000);
  try {
    const response = await fetch('/api/robot/state',
      { cache: 'no-store', signal: controller.signal });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    currentState = await response.json();
    connection.textContent = 'Connected';
    connection.classList.add('online');
    document.getElementById('localization').textContent = currentState.pose ? 'Available' : 'Unavailable';
    document.getElementById('navigation').textContent = currentState.navigation.status;
    const battery = currentState.battery;
    document.getElementById('battery').textContent = battery?.status === 'valid' ?
      `${battery.voltage_v.toFixed(2)} V` :
      (battery?.status === 'stale' || battery?.status === 'invalid' ?
        `Unavailable (${battery.status})` :
        (Number.isFinite(currentState.battery_percent) ?
          `${Math.round(currentState.battery_percent)}%` : 'Unavailable'));
    document.getElementById('position').textContent = currentState.pose ?
      `${currentState.pose.x.toFixed(2)}, ${currentState.pose.y.toFixed(2)} m` : '--';
    document.getElementById('map-info').textContent = currentState.map ?
      `${currentState.map.width} × ${currentState.map.height} · ${currentState.map.resolution.toFixed(3)} m/cell` :
      'Waiting for /map';
    if (explorationEnabled) {
      document.getElementById('exploration-state').textContent =
        `${currentState.exploration.status}${currentState.exploration.reason ?
          ` · ${currentState.exploration.reason}` : ''}`;
    }
    updateButtons();
    draw();
  } catch (error) {
    connection.textContent = 'Disconnected';
    connection.classList.remove('online');
    document.getElementById('battery').textContent = 'Unavailable';
  } finally {
    clearTimeout(timeout);
    statePending = false;
  }
}

// Check navigation support before opening a control session.
async function connectNavigation() {
  const response = await fetch('/api/robot/capabilities');
  if (!response.ok) return;
  const capabilities = await response.json();
  navigationEnabled = capabilities.navigation;
  explorationEnabled = capabilities.exploration;
  corridorPrecheckOnly = capabilities.corridor_precheck_only === true;
  const corridorTrial = capabilities.corridor_trial === true;
  corridorEnabled = corridorPrecheckOnly || corridorTrial || capabilities.offline_corridor === true;
  if (!navigationEnabled && !explorationEnabled) return;
  document.getElementById('mode-note').textContent = corridorPrecheckOnly ?
    'Live corridor precheck · Motion disabled' : corridorTrial ?
    'Supervised live exploration · Motion requires release' : corridorEnabled ?
    'Offline corridor exploration · Simulated inputs only' : 'Live ROS data · Nav2 navigation enabled';
  document.getElementById('nav-controls').hidden = !navigationEnabled;
  document.getElementById('corridor-controls').hidden = !corridorEnabled;
  document.getElementById('exploration-start').hidden = corridorEnabled;
  if (corridorPrecheckOnly) {
    document.getElementById('corridor-note').textContent = 'Live sensors and mapping only. Motion cannot be released.';
    document.getElementById('exploration-release').hidden = true;
    document.getElementById('exploration-confirm_detour').hidden = true;
    document.getElementById('exploration-pause').hidden = true;
  }
  if (explorationEnabled) document.getElementById('exploration-controls').hidden = false;
  const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
  // Connect the browser session used to identify navigation requests.
  function openSession() {
    const socket = new WebSocket(`${protocol}//${location.host}/api/ws`);
    socket.onmessage = (event) => {
      clientId = JSON.parse(event.data).client_id;
      if (corridorEnabled && document.visibilityState === 'visible') socket.send('heartbeat');
      updateButtons();
    };
    socket.onclose = () => {
      clientId = null;
      updateButtons();
      setTimeout(openSession, 1000);
    };
    socket.onerror = () => socket.close();
  }
  openSession();
}

canvas.addEventListener('click', (event) => {
  if (!navigationEnabled || !mapView || !currentState?.map) return;
  const grid = currentState.map;
  const rect = canvas.getBoundingClientRect();
  const gx = Math.floor((event.clientX - rect.left - mapView.left) / mapView.scale);
  const gy = Math.floor(grid.height - (event.clientY - rect.top - mapView.top) / mapView.scale);
  if (gx < 0 || gy < 0 || gx >= grid.width || gy >= grid.height ||
      grid.data[gy * grid.width + gx] !== 0) return;
  const x = (gx + .5) * grid.resolution;
  const y = (gy + .5) * grid.resolution;
  const yaw = grid.origin.yaw;
  selectedTarget = {
    x: grid.origin.x + Math.cos(yaw) * x - Math.sin(yaw) * y,
    y: grid.origin.y + Math.sin(yaw) * x + Math.cos(yaw) * y,
  };
  document.getElementById('selected-goal').textContent =
    `${selectedTarget.x.toFixed(2)}, ${selectedTarget.y.toFixed(2)} m`;
  updateButtons();
  draw();
});

// Submit a navigation action with the session identity.
async function navigationRequest(path, payload) {
  if (!clientId) return;
  try {
    const response = await fetch(path, {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ client_id: clientId, ...payload }),
    });
    const result = await response.json();
    document.getElementById('nav-message').textContent = response.ok ?
      `Goal ${result.goal_id}: ${result.status}` : (result.detail || 'Request rejected');
    await refresh();
  } catch (error) {
    document.getElementById('nav-message').textContent = 'Connection lost';
  }
}

document.getElementById('send-goal').addEventListener('click', () => {
  if (selectedTarget) navigationRequest('/api/robot/navigate', selectedTarget);
});
document.getElementById('cancel-goal').addEventListener('click', () => {
  navigationRequest('/api/robot/cancel', {});
});
for (const action of ['start', 'pause', 'stop', 'precheck', 'release', 'confirm_detour']) {
  document.getElementById(`exploration-${action}`).addEventListener('click', async () => {
    if (!clientId) return;
    try {
      const response = await fetch('/api/robot/explore', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ client_id: clientId, action,
          route_revision: currentState?.exploration?.corridor?.route_revision }),
      });
      const result = await response.json();
      document.getElementById('exploration-message').textContent = response.ok ?
        (result.corridor?.phase || result.status) : (result.detail || 'Request rejected');
      await refresh();
    } catch (error) {
      document.getElementById('exploration-message').textContent = 'Connection lost';
    }
  });
}

window.addEventListener('resize', () => { draw(); drawLaser(); });
refresh();
setInterval(refresh, 2000);
refreshLaser();
setInterval(refreshLaser, 250);
refreshCamera();
setInterval(refreshCamera, 2000);
connectNavigation();
