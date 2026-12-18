// Run the simulation page with backend updates or a local grid model.
const canvas = document.getElementById('mapCanvas');
const ctx = canvas.getContext('2d');
const width = 46;
const height = 34;
const map = Array(width * height).fill(0);
// Convert a cell location to its row-major index.
const index = (x, y) => y * width + x;
// Check the simulated map boundaries.
const inside = (x, y) => x >= 0 && y >= 0 && x < width && y < height;
// Require a known free cell before planning through it.
const free = (x, y) => inside(x, y) && map[index(x, y)] === 0;
// Find the grid cell containing a continuous position.
const cellOf = (point) => [Math.floor(point.x), Math.floor(point.y)];
// Enumerate the four axis-aligned neighbours of a cell.
const neighbors = (x, y) => [[x + 1, y], [x - 1, y], [x, y + 1], [x, y - 1]];

for (let y = 0; y < height; y += 1) {
  for (let x = 0; x < width; x += 1) {
    if (x === 0 || y === 0 || x === width - 1 || y === height - 1) map[index(x, y)] = 1;
    if (x >= 32 && x < width - 1 && y >= 2 && y <= 16) map[index(x, y)] = -1;
  }
}
for (let y = 4; y <= 14; y += 1) if (y < 9 || y > 11) map[index(22, y)] = 1;
for (let x = 7; x <= 27; x += 1) if (x < 17 || x > 20) map[index(x, 25)] = 1;
for (let x = 31; x <= 40; x += 1) if (x < 35 || x > 37) map[index(x, 21)] = 1;
for (let y = 5; y <= 9; y += 1) map[index(9, y)] = 1;
for (let x = 5; x <= 9; x += 1) map[index(x, 9)] = 1;

const state = {
  x: 13.5, y: 18.5, theta: 0,
  mode: 'standby', estop: false, target: null, path: [],
  activeControl: null, exploreState: 'Idle', focusPulse: 0,
  startedAt: Date.now(),
};
let backendMode = false;
let backendConnected = false;
let backendControl = null;
let backendHeartbeat = null;
let commandQueue = Promise.resolve();
let stateSocket = null;
let backendClientId = null;
let manualAvailable = true;
let connectionLossLogged = false;
const view = { scale: 1, offsetX: 0, offsetY: 0, dpr: 1 };
const els = Object.fromEntries([
  'modeValue', 'modeDetail', 'localizationValue', 'scanValue', 'batteryValue',
  'uptimeValue', 'destinationValue', 'exploreState', 'navigateButton',
  'cancelButton', 'exploreButton', 'pauseExploreButton', 'stopExploreButton',
  'estopButton', 'resetButton', 'mapCoordinate', 'eventLog', 'clock',
].map((id) => [id, document.getElementById(id)]));
const translations = {
  en: {
    pageTitle: 'Rover Mission Console', brand: 'SPACE EXPLORER', title: 'Mission Console',
    simulation: 'SIMULATION', statusSection: '01 / STATUS', overview: 'Rover overview',
    currentMode: 'CURRENT MODE', localization: 'Localization', laserScan: 'Laser scan',
    battery: 'Battery', session: 'Session', driveSection: '02 / DRIVE',
    manualControl: 'Manual control', holdToMove: 'Hold a button to move. Release to stop.',
    driveControls: 'Manual drive controls', rotateLeft: 'Rotate left', moveForward: 'Move forward',
    rotateRight: 'Rotate right', strafeLeft: 'Strafe left', stopMovement: 'Stop movement',
    strafeRight: 'Strafe right', moveBackward: 'Move backward', stopShort: 'STOP',
    emergencyStop: 'EMERGENCY STOP', reset: 'Reset', keyboardHint: 'Keyboard: W A S D move · Q E rotate',
    environmentSection: '03 / ENVIRONMENT', explorationMap: 'Exploration map',
    gridScale: 'Grid 0.10 m', locateRover: 'Locate rover',
    mapDescription: 'Simulated occupancy map with rover and target',
    liveMap: 'LIVE MAP / SIMULATED', free: 'Free', obstacle: 'Obstacle', unknown: 'Unknown',
    frontier: 'Frontier', mapHint: 'Click a free cell to set a destination.',
    missionSection: '04 / MISSION', taskControl: 'Task control',
    selectedDestination: 'SELECTED DESTINATION', navigate: 'Navigate to target',
    cancelNavigation: 'Cancel navigation', frontierExploration: 'FRONTIER EXPLORATION',
    startExploration: 'Start exploration', resumeExploration: 'Resume exploration',
    pause: 'Pause', stop: 'Stop', cameraSection: '05 / CAMERA', cameraView: 'Camera view',
    offline: 'OFFLINE', noCameraFeed: 'No camera feed',
    cameraHint: 'Video will appear here when connected.', eventsSection: '06 / EVENTS',
    activityLog: 'Activity log', footer: 'Local simulation · No hardware commands are sent',
    ready: 'Ready', simulated: 'Simulated', noTarget: 'No target selected',
    switchToChinese: 'Switch to Chinese', switchToEnglish: 'Switch to English',
    'mode.standby': 'Standby', 'mode.manual': 'Manual drive', 'mode.navigate': 'Navigating',
    'mode.explore': 'Exploring', 'mode.paused': 'Paused', 'mode.emergency': 'Emergency stop',
    'mode.disconnected': 'Disconnected',
    'detail.standby': 'Awaiting a command', 'detail.manual': 'Hold to move · release to stop',
    'detail.navigate': 'Moving toward selected target', 'detail.explore': 'Finding unknown space',
    'detail.paused': 'Exploration paused', 'detail.emergency': 'Motion disabled',
    'detail.disconnected': 'Waiting for simulation backend',
    'explore.idle': 'Idle', 'explore.running': 'Running', 'explore.paused': 'Paused',
    'explore.complete': 'Complete',
    simulationReady: 'Simulation ready', missionCancelled: 'Mission cancelled for manual control',
    noFreePath: 'No free path to the selected target', alreadyAtTarget: 'Rover is already at that target',
    noFrontiers: 'No more reachable frontiers', frontierSelected: 'Exploration target selected',
    frontierReached: 'Frontier reached · map expanded', targetReached: 'Simulated target reached',
    selectFreeCell: 'Select a free cell on the map', destinationSelected: 'Destination selected on map',
    motionStopped: 'Motion stopped', emergencyActivated: 'Emergency stop activated',
    emergencyReset: 'Emergency stop reset', navigationStarted: 'Navigation started',
    navigationCancelled: 'Navigation cancelled', explorationResumed: 'Exploration resumed',
    explorationStarted: 'Exploration started', explorationPaused: 'Exploration paused',
    explorationStopped: 'Exploration stopped', backendUnavailable: 'Simulation backend unavailable',
    requestRejected: 'Command was not accepted', unavailable: 'Unavailable',
  },
  zh: {
    pageTitle: '小车任务控制台', brand: '空间探索者', title: '任务控制台',
    simulation: '模拟运行', statusSection: '01 / 状态', overview: '小车概览',
    currentMode: '当前模式', localization: '定位', laserScan: '激光扫描',
    battery: '电量', session: '运行时间', driveSection: '02 / 驾驶',
    manualControl: '手动控制', holdToMove: '按住按钮移动，松开即停止。',
    driveControls: '手动驾驶控制', rotateLeft: '左旋转', moveForward: '前进',
    rotateRight: '右旋转', strafeLeft: '左平移', stopMovement: '停止移动',
    strafeRight: '右平移', moveBackward: '后退', stopShort: '停止',
    emergencyStop: '紧急停止', reset: '复位', keyboardHint: '键盘：W A S D 移动 · Q E 旋转',
    environmentSection: '03 / 环境', explorationMap: '探索地图',
    gridScale: '网格 0.10 米', locateRover: '定位小车',
    mapDescription: '显示小车和目标的模拟栅格地图',
    liveMap: '实时地图 / 模拟', free: '可通行', obstacle: '障碍', unknown: '未知',
    frontier: '边界', mapHint: '点击可通行网格以设置目标点。',
    missionSection: '04 / 任务', taskControl: '任务控制',
    selectedDestination: '当前目标点', navigate: '导航至目标点',
    cancelNavigation: '取消导航', frontierExploration: '边界探索',
    startExploration: '开始探索', resumeExploration: '继续探索',
    pause: '暂停', stop: '停止', cameraSection: '05 / 摄像头', cameraView: '摄像头画面',
    offline: '离线', noCameraFeed: '暂无摄像头画面',
    cameraHint: '连接后将在此处显示视频。', eventsSection: '06 / 事件',
    activityLog: '活动记录', footer: '本地模拟运行 · 不发送硬件指令',
    ready: '就绪', simulated: '模拟数据', noTarget: '尚未选择目标点',
    switchToChinese: '切换至中文', switchToEnglish: 'Switch to English',
    'mode.standby': '待命', 'mode.manual': '手动驾驶', 'mode.navigate': '导航中',
    'mode.explore': '探索中', 'mode.paused': '已暂停', 'mode.emergency': '紧急停止',
    'mode.disconnected': '连接已断开',
    'detail.standby': '等待指令', 'detail.manual': '按住移动 · 松开停止',
    'detail.navigate': '正在前往目标点', 'detail.explore': '正在探索未知区域',
    'detail.paused': '探索已暂停', 'detail.emergency': '移动已禁用',
    'detail.disconnected': '等待模拟后端重新连接',
    'explore.idle': '空闲', 'explore.running': '运行中', 'explore.paused': '已暂停',
    'explore.complete': '已完成',
    simulationReady: '模拟运行已就绪', missionCancelled: '手动控制已取消当前任务',
    noFreePath: '没有通往所选目标点的可通行路径', alreadyAtTarget: '小车已位于目标点',
    noFrontiers: '没有更多可到达的探索边界', frontierSelected: '已选择探索目标点',
    frontierReached: '已到达探索边界 · 地图已扩展', targetReached: '已到达模拟目标点',
    selectFreeCell: '请在地图上选择可通行网格', destinationSelected: '已在地图上选择目标点',
    motionStopped: '移动已停止', emergencyActivated: '紧急停止已触发',
    emergencyReset: '紧急停止已复位', navigationStarted: '导航已开始',
    navigationCancelled: '导航已取消', explorationResumed: '探索已继续',
    explorationStarted: '探索已开始', explorationPaused: '探索已暂停',
    explorationStopped: '探索已停止', backendUnavailable: '模拟后端连接中断',
    requestRejected: '指令未被接受', unavailable: '不可用',
  },
};
let language = localStorage.getItem('rover-language') === 'en' ? 'en' : 'zh';
// Look up a simulation label in the selected language.
const t = (key) => translations[language][key];

// Refresh the visible simulation labels.
function setLanguage(nextLanguage) {
  language = nextLanguage;
  localStorage.setItem('rover-language', language);
  document.documentElement.lang = language === 'zh' ? 'zh-CN' : 'en';
  document.title = t('pageTitle');
  document.querySelectorAll('[data-i18n]').forEach((element) => {
    element.textContent = t(element.dataset.i18n);
  });
  document.querySelectorAll('[data-i18n-aria-label]').forEach((element) => {
    element.setAttribute('aria-label', t(element.dataset.i18nAriaLabel));
  });
  const button = document.getElementById('languageButton');
  button.textContent = language === 'zh' ? 'English' : '中文';
  button.setAttribute('aria-label', t(language === 'zh' ? 'switchToEnglish' : 'switchToChinese'));
  els.eventLog.querySelectorAll('[data-message-key]').forEach((element) => {
    element.textContent = t(element.dataset.messageKey);
  });
  refreshUI();
}

// Record a localized event in the activity panel.
function log(messageKey) {
  const item = document.createElement('li');
  const time = document.createElement('time');
  time.textContent = new Date().toLocaleTimeString('en-GB', { hour12: false }).slice(0, 5);
  const text = document.createElement('span');
  text.dataset.messageKey = messageKey;
  text.textContent = t(messageKey);
  item.append(time, text);
  els.eventLog.prepend(item);
  while (els.eventLog.children.length > 6) els.eventLog.lastChild.remove();
}

// Apply the latest server state to the simulation view.
function applySnapshot(snapshot) {
  backendMode = true;
  state.x = snapshot.pose.x;
  state.y = snapshot.pose.y;
  state.theta = snapshot.pose.theta;
  state.mode = snapshot.mode;
  state.estop = snapshot.estop;
  state.target = snapshot.target;
  state.path = snapshot.path;
  state.exploreState = snapshot.explore_state;
  state.activeControl = snapshot.control;
  state.startedAt = Date.now() - snapshot.uptime_seconds * 1000;
  map.splice(0, map.length, ...snapshot.map);
  els.eventLog.replaceChildren();
  for (const event of snapshot.events) {
    const item = document.createElement('li');
    const time = document.createElement('time');
    time.textContent = event.time;
    const message = document.createElement('span');
    message.dataset.messageKey = event.key;
    message.textContent = t(event.key);
    item.append(time, message);
    els.eventLog.append(item);
  }
  document.querySelectorAll('[data-control]').forEach((button) => {
    button.classList.toggle('active', button.dataset.control === snapshot.control);
  });
  refreshUI();
}

// Try to use the server-backed simulation.
async function connectBackend() {
  try {
    const response = await fetch('/api/state');
    if (!response.ok) return;
    applySnapshot(await response.json());
    openStateSocket();
  } catch (error) {
    if (backendMode) log('backendUnavailable');
  }
}

// Subscribe to state updates from the backend.
function openStateSocket() {
  const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
  const socket = new WebSocket(`${protocol}//${location.host}/api/ws`);
  stateSocket = socket;
  socket.onmessage = (event) => {
    if (stateSocket !== socket) return;
    const snapshot = JSON.parse(event.data);
    backendClientId = snapshot.client_id;
    manualAvailable = snapshot.manual_available;
    backendConnected = true;
    connectionLossLogged = false;
    applySnapshot(snapshot);
  };
  socket.onclose = () => {
    if (stateSocket !== socket) return;
    backendConnected = false;
    backendClientId = null;
    manualAvailable = false;
    backendControl = null;
    clearTimeout(backendHeartbeat);
    if (!connectionLossLogged) {
      log('backendUnavailable');
      connectionLossLogged = true;
    }
    refreshUI();
    setTimeout(openStateSocket, 1000);
  };
  socket.onerror = () => socket.close();
}

// Queue actions so the backend receives them in the order they were issued.
function sendBackend(action, payload = {}) {
  // Post the command and apply the returned snapshot while the connection is active.
  const request = async () => {
    if (!backendConnected) return;
    try {
      const response = await fetch('/api/command', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ action, client_id: backendClientId, ...payload }),
      });
      if (!response.ok) { log('requestRejected'); return; }
      applySnapshot(await response.json());
    } catch (error) {
      backendConnected = false;
      if (stateSocket) stateSocket.close();
    }
  };
  commandQueue = commandQueue.then(request, request);
  return commandQueue;
}

// Refresh an active manual control request.
async function manualHeartbeat(control) {
  if (backendControl !== control) return;
  await sendBackend('manual', { control });
  if (backendControl === control && backendConnected) {
    backendHeartbeat = setTimeout(() => manualHeartbeat(control), 100);
  } else if (!backendConnected) {
    backendControl = null;
  }
}

// Resize the map drawing surface for the available space.
function resizeCanvas() {
  const rect = canvas.getBoundingClientRect();
  view.dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(rect.width * view.dpr);
  canvas.height = Math.round(rect.height * view.dpr);
  view.scale = Math.min(rect.width / width, rect.height / height);
  view.offsetX = (rect.width - width * view.scale) / 2;
  view.offsetY = (rect.height - height * view.scale) / 2;
  draw();
}

// Convert simulation coordinates into drawing coordinates.
function pixel(x, y) {
  return [view.offsetX + x * view.scale, view.offsetY + y * view.scale];
}

// Test whether a free cell touches unexplored space.
function isFrontier(x, y) {
  return free(x, y) && neighbors(x, y).some(([nx, ny]) => inside(nx, ny) && map[index(nx, ny)] === -1);
}

// Render the simulated map, robot and route.
function draw() {
  const rect = canvas.getBoundingClientRect();
  ctx.setTransform(view.dpr, 0, 0, view.dpr, 0, 0);
  ctx.clearRect(0, 0, rect.width, rect.height);
  ctx.fillStyle = '#0a1823';
  ctx.fillRect(0, 0, rect.width, rect.height);
  const s = view.scale;

  for (let y = 0; y < height; y += 1) {
    for (let x = 0; x < width; x += 1) {
      const [px, py] = pixel(x, y);
      const value = map[index(x, y)];
      ctx.fillStyle = value === 1 ? '#81929e' : value === -1 ? '#102330' : '#203d4a';
      ctx.fillRect(px + .5, py + .5, s - 1, s - 1);
      if (value === -1 && s > 8) {
        ctx.strokeStyle = '#183344';
        ctx.beginPath();
        ctx.moveTo(px + 2, py + s - 2);
        ctx.lineTo(px + s - 2, py + 2);
        ctx.stroke();
      }
      if (isFrontier(x, y)) {
        ctx.fillStyle = '#64d9c7';
        ctx.fillRect(px + s * .38, py + s * .38, s * .24, s * .24);
      }
    }
  }

  ctx.strokeStyle = '#6eb6b71a';
  ctx.lineWidth = 1;
  for (let x = 0; x <= width; x += 4) {
    const [px] = pixel(x, 0);
    ctx.beginPath(); ctx.moveTo(px, view.offsetY); ctx.lineTo(px, view.offsetY + height * s); ctx.stroke();
  }
  for (let y = 0; y <= height; y += 4) {
    const [, py] = pixel(0, y);
    ctx.beginPath(); ctx.moveTo(view.offsetX, py); ctx.lineTo(view.offsetX + width * s, py); ctx.stroke();
  }

  const [rx, ry] = pixel(state.x, state.y);
  ctx.strokeStyle = '#5adacc54';
  ctx.lineWidth = 1;
  for (let beam = 0; beam < 24; beam += 1) {
    const angle = beam * Math.PI / 12;
    let range = 0;
    while (range < 7) {
      const cx = Math.floor(state.x + Math.cos(angle) * range);
      const cy = Math.floor(state.y + Math.sin(angle) * range);
      if (!free(cx, cy)) break;
      range += .3;
    }
    const [ex, ey] = pixel(state.x + Math.cos(angle) * range, state.y + Math.sin(angle) * range);
    ctx.beginPath(); ctx.moveTo(rx, ry); ctx.lineTo(ex, ey); ctx.stroke();
  }

  if (state.path.length) {
    ctx.strokeStyle = '#6ee0cbad';
    ctx.lineWidth = Math.max(2, s * .13);
    ctx.setLineDash([s * .3, s * .2]);
    ctx.beginPath(); ctx.moveTo(rx, ry);
    for (const point of state.path) {
      const [px, py] = pixel(point.x, point.y);
      ctx.lineTo(px, py);
    }
    ctx.stroke();
    ctx.setLineDash([]);
  }

  if (state.target) {
    const [tx, ty] = pixel(state.target.x, state.target.y);
    ctx.strokeStyle = '#ffd18b'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(tx, ty, s * .64, 0, Math.PI * 2); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(tx - s, ty); ctx.lineTo(tx + s, ty);
    ctx.moveTo(tx, ty - s); ctx.lineTo(tx, ty + s); ctx.stroke();
  }

  if (state.focusPulse > 0) {
    ctx.strokeStyle = `rgba(110, 224, 203, ${state.focusPulse * .8})`;
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(rx, ry, s * (1.2 + 2 * (1 - state.focusPulse)), 0, Math.PI * 2); ctx.stroke();
  }
  ctx.save();
  ctx.translate(rx, ry);
  ctx.rotate(state.theta);
  ctx.fillStyle = state.estop ? '#f2727e' : '#91ffe0';
  ctx.strokeStyle = '#082631'; ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(0, -s * .8); ctx.lineTo(s * .62, s * .6); ctx.lineTo(0, s * .31);
  ctx.lineTo(-s * .62, s * .6); ctx.closePath(); ctx.fill(); ctx.stroke();
  ctx.restore();
}

// Search the free grid for a route to the target.
function pathTo(target) {
  const [sx, sy] = cellOf(state);
  const [tx, ty] = cellOf(target);
  if (!free(sx, sy) || !free(tx, ty)) return null;
  const start = index(sx, sy);
  const finish = index(tx, ty);
  const queue = [start];
  const previous = new Map([[start, -1]]);
  for (let head = 0; head < queue.length && !previous.has(finish); head += 1) {
    const current = queue[head];
    const x = current % width, y = Math.floor(current / width);
    for (const [nx, ny] of neighbors(x, y)) {
      if (!free(nx, ny)) continue;
      const next = index(nx, ny);
      if (previous.has(next)) continue;
      previous.set(next, current);
      queue.push(next);
    }
  }
  if (!previous.has(finish)) return null;
  const route = [];
  for (let at = finish; at !== start; at = previous.get(at)) {
    route.push({ x: at % width + .5, y: Math.floor(at / width) + .5 });
  }
  return route.reverse();
}

// Find an accessible boundary of the unexplored area.
function nearestFrontier() {
  let best = null;
  let bestDistance = Infinity;
  for (let y = 1; y < height - 1; y += 1) {
    for (let x = 1; x < width - 1; x += 1) {
      if (!isFrontier(x, y)) continue;
      const distance = Math.hypot(x + .5 - state.x, y + .5 - state.y);
      if (distance < 1.3 || distance >= bestDistance) continue;
      const candidate = { x: x + .5, y: y + .5 };
      if (pathTo(candidate)) { best = candidate; bestDistance = distance; }
    }
  }
  return best;
}

// Refresh buttons and readouts from the current task state.
function refreshUI() {
  const disconnected = backendMode && !backendConnected;
  const displayMode = disconnected ? 'disconnected' : state.mode;
  els.modeValue.textContent = t(`mode.${displayMode}`);
  els.modeDetail.textContent = t(`detail.${displayMode}`);
  els.localizationValue.textContent = t(disconnected ? 'unavailable' : 'ready');
  els.scanValue.textContent = t(disconnected ? 'unavailable' : 'simulated');
  els.batteryValue.textContent = disconnected ? '--' : '82%';
  const seconds = Math.floor((Date.now() - state.startedAt) / 1000);
  els.uptimeValue.textContent = `${String(Math.floor(seconds / 60)).padStart(2, '0')}:${String(seconds % 60).padStart(2, '0')}`;
  els.destinationValue.textContent = state.target ?
    `X ${(state.target.x * .1).toFixed(2)} m · Y ${(state.target.y * .1).toFixed(2)} m` : t('noTarget');
  els.mapCoordinate.textContent = `X ${(state.x * .1).toFixed(2)} · Y ${(state.y * .1).toFixed(2)} m`;
  els.exploreState.textContent = t(`explore.${state.exploreState.toLowerCase()}`);
  els.navigateButton.disabled = !state.target || state.estop || state.mode === 'navigate' ||
    state.mode === 'explore' || state.exploreState === 'Paused' ||
    disconnected;
  els.cancelButton.disabled = state.mode !== 'navigate' || disconnected;
  els.exploreButton.disabled = state.estop || state.mode === 'explore' ||
    (backendMode && state.mode === 'navigate') || disconnected;
  els.exploreButton.textContent = t(state.exploreState === 'Paused' ? 'resumeExploration' : 'startExploration');
  els.pauseExploreButton.disabled = state.mode !== 'explore' || disconnected;
  els.stopExploreButton.disabled = state.estop ||
    (state.mode !== 'explore' && state.exploreState !== 'Paused') || disconnected;
  els.resetButton.disabled = !state.estop || disconnected;
  els.estopButton.disabled = disconnected;
  document.getElementById('stopButton').disabled = disconnected;
  if (backendMode) {
    document.querySelectorAll('[data-control]').forEach((button) => {
      button.disabled = !backendConnected || !manualAvailable || state.estop ||
        ['navigate', 'explore', 'paused'].includes(state.mode);
    });
  }
  els.estopButton.classList.toggle('latched', state.estop);
  els.clock.textContent = new Date().toLocaleTimeString('en-GB', { hour12: false });
}

// End the current simulated task.
function stopMission() {
  state.path = [];
  state.target = null;
  state.activeControl = null;
  state.mode = state.estop ? 'emergency' : 'standby';
  state.exploreState = 'Idle';
  refreshUI();
}

// Begin motion for a held direction.
function beginManual(control) {
  if (backendMode) {
    if (!backendConnected || !manualAvailable || backendControl) return;
    backendControl = control;
    manualHeartbeat(control);
    return;
  }
  if (state.estop) return;
  if (state.mode === 'navigate' || state.mode === 'explore' || state.mode === 'paused') {
    stopMission();
    log('missionCancelled');
  }
  state.mode = 'manual';
  state.activeControl = control;
  document.querySelectorAll('[data-control]').forEach((button) => {
    button.classList.toggle('active', button.dataset.control === control);
  });
  refreshUI();
}

// Release the matching direction and stop manual movement.
function endManual(control) {
  if (backendMode) {
    if (backendControl !== control) return;
    backendControl = null;
    clearTimeout(backendHeartbeat);
    sendBackend('stop');
    return;
  }
  if (state.activeControl !== control) return;
  state.activeControl = null;
  state.mode = state.estop ? 'emergency' : 'standby';
  document.querySelectorAll('[data-control]').forEach((button) => button.classList.remove('active'));
  refreshUI();
}

// Prepare a route for a chosen or automatically selected destination.
function launchTarget(target, exploring) {
  const route = pathTo(target);
  if (!route) {
    log('noFreePath');
    return false;
  }
  if (!route.length && !exploring) {
    state.target = null;
    log('alreadyAtTarget');
    refreshUI();
    return false;
  }
  state.target = target;
  state.path = route;
  state.mode = exploring ? 'explore' : 'navigate';
  state.exploreState = exploring ? 'Running' : 'Idle';
  refreshUI();
  return true;
}

// Expose nearby cells as the virtual robot moves.
function revealAround(point) {
  for (let y = Math.floor(point.y - 3); y <= point.y + 3; y += 1) {
    for (let x = Math.floor(point.x - 3); x <= point.x + 3; x += 1) {
      if (inside(x, y) && map[index(x, y)] === -1 && Math.hypot(x + .5 - point.x, y + .5 - point.y) <= 3) {
        map[index(x, y)] = 0;
      }
    }
  }
}

// Advance the exploration search to another destination.
function nextFrontier() {
  const next = nearestFrontier();
  if (!next) {
    state.mode = 'standby';
    state.exploreState = 'Complete';
    state.target = null;
    state.path = [];
    log('noFrontiers');
    refreshUI();
    return;
  }
  if (launchTarget(next, true)) log('frontierSelected');
}

// Handle completion of a simulated route.
function arrive() {
  state.path = [];
  if (state.mode === 'explore') {
    revealAround(state.target);
    log('frontierReached');
    nextFrontier();
  } else {
    log('targetReached');
    state.target = null;
    state.mode = 'standby';
    refreshUI();
  }
}

canvas.addEventListener('click', (event) => {
  if (state.estop || ['navigate', 'explore', 'paused'].includes(state.mode)) return;
  const rect = canvas.getBoundingClientRect();
  const x = Math.floor((event.clientX - rect.left - view.offsetX) / view.scale);
  const y = Math.floor((event.clientY - rect.top - view.offsetY) / view.scale);
  if (!free(x, y)) { log('selectFreeCell'); return; }
  if (backendMode) { sendBackend('target', { x: x + .5, y: y + .5 }); return; }
  state.target = { x: x + .5, y: y + .5 };
  state.path = [];
  log('destinationSelected');
  refreshUI();
});

document.querySelectorAll('[data-control]').forEach((button) => {
  const control = button.dataset.control;
  button.addEventListener('pointerdown', (event) => {
    event.preventDefault();
    button.setPointerCapture(event.pointerId);
    beginManual(control);
  });
  button.addEventListener('pointerup', () => endManual(control));
  button.addEventListener('pointercancel', () => endManual(control));
  button.addEventListener('lostpointercapture', () => endManual(control));
});

const keys = { w: 'forward', s: 'backward', a: 'left', d: 'right', q: 'rotate-left', e: 'rotate-right' };
window.addEventListener('keydown', (event) => {
  const control = keys[event.key.toLowerCase()];
  if (!control || event.repeat || ['INPUT', 'TEXTAREA'].includes(document.activeElement.tagName)) return;
  event.preventDefault();
  beginManual(control);
});
window.addEventListener('keyup', (event) => {
  const control = keys[event.key.toLowerCase()];
  if (control) endManual(control);
});
window.addEventListener('blur', () => {
  if (backendMode && backendControl) endManual(backendControl);
  else if (state.activeControl) endManual(state.activeControl);
});

document.getElementById('stopButton').addEventListener('click', () => {
  if (backendMode) {
    backendControl = null;
    clearTimeout(backendHeartbeat);
    sendBackend('stop');
    return;
  }
  stopMission();
  document.querySelectorAll('[data-control]').forEach((button) => button.classList.remove('active'));
  log('motionStopped');
});
els.estopButton.addEventListener('click', () => {
  if (backendMode) {
    backendControl = null;
    clearTimeout(backendHeartbeat);
    sendBackend('estop');
    return;
  }
  state.estop = true;
  state.path = [];
  state.activeControl = null;
  state.mode = 'emergency';
  if (state.exploreState === 'Running') state.exploreState = 'Paused';
  document.querySelectorAll('[data-control]').forEach((button) => button.classList.remove('active'));
  log('emergencyActivated');
  refreshUI();
});
els.resetButton.addEventListener('click', () => {
  if (backendMode) { sendBackend('reset'); return; }
  state.estop = false;
  state.mode = 'standby';
  log('emergencyReset');
  refreshUI();
});
els.navigateButton.addEventListener('click', () => {
  if (backendMode) { sendBackend('navigate'); return; }
  if (state.target && !state.estop && launchTarget(state.target, false)) log('navigationStarted');
});
els.cancelButton.addEventListener('click', () => {
  if (backendMode) { sendBackend('cancel'); return; }
  stopMission();
  log('navigationCancelled');
});
els.exploreButton.addEventListener('click', () => {
  if (backendMode) { sendBackend('explore_start'); return; }
  if (state.estop) return;
  if (state.mode === 'navigate') stopMission();
  if (state.exploreState === 'Paused' && state.target && state.path.length) {
    state.mode = 'explore';
    state.exploreState = 'Running';
    log('explorationResumed');
    refreshUI();
  } else {
    state.mode = 'explore';
    state.exploreState = 'Running';
    log('explorationStarted');
    nextFrontier();
  }
});
els.pauseExploreButton.addEventListener('click', () => {
  if (backendMode) { sendBackend('explore_pause'); return; }
  state.mode = 'paused';
  state.exploreState = 'Paused';
  log('explorationPaused');
  refreshUI();
});
els.stopExploreButton.addEventListener('click', () => {
  if (backendMode) { sendBackend('explore_stop'); return; }
  stopMission();
  log('explorationStopped');
});
document.getElementById('centerButton').addEventListener('click', () => { state.focusPulse = 1; });

let lastFrame = performance.now();
// Advance the local simulation and repaint the scene.
function tick(now) {
  if (backendMode) {
    draw();
    requestAnimationFrame(tick);
    return;
  }
  const dt = Math.min((now - lastFrame) / 1000, .05);
  lastFrame = now;
  if (state.activeControl && !state.estop) {
    const speed = 3.0 * dt;
    const forwardX = Math.sin(state.theta), forwardY = -Math.cos(state.theta);
    const leftX = -Math.cos(state.theta), leftY = -Math.sin(state.theta);
    let dx = 0, dy = 0;
    switch (state.activeControl) {
      case 'forward': dx = forwardX * speed; dy = forwardY * speed; break;
      case 'backward': dx = -forwardX * speed; dy = -forwardY * speed; break;
      case 'left': dx = leftX * speed; dy = leftY * speed; break;
      case 'right': dx = -leftX * speed; dy = -leftY * speed; break;
      case 'rotate-left': state.theta -= 1.4 * dt; break;
      case 'rotate-right': state.theta += 1.4 * dt; break;
    }
    if (free(Math.floor(state.x + dx), Math.floor(state.y + dy))) {
      state.x += dx; state.y += dy;
    }
  } else if ((state.mode === 'navigate' || state.mode === 'explore') && state.path.length) {
    const next = state.path[0];
    const dx = next.x - state.x, dy = next.y - state.y;
    const distance = Math.hypot(dx, dy);
    const move = Math.min(distance, 2.8 * dt);
    if (distance > 0) { state.x += dx / distance * move; state.y += dy / distance * move; }
    if (distance <= move + .01) {
      state.x = next.x; state.y = next.y;
      state.path.shift();
      if (!state.path.length) arrive();
    }
  }
  state.focusPulse = Math.max(0, state.focusPulse - dt * .75);
  draw();
  requestAnimationFrame(tick);
}

window.addEventListener('resize', resizeCanvas);
document.getElementById('languageButton').addEventListener('click', () => {
  setLanguage(language === 'zh' ? 'en' : 'zh');
});
setLanguage(language);
log('simulationReady');
resizeCanvas();
setInterval(refreshUI, 1000);
requestAnimationFrame(tick);
connectBackend();
