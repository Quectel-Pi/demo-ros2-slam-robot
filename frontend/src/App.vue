<script setup lang="ts">
// Coordinate the operator screen, session lifecycle, map actions and camera preview.
import { Activity, ArrowDown, ArrowLeft, ArrowRight, ArrowUp, Bot, Camera, ChevronRight, CircleStop,
  ClipboardList, Compass, Crosshair, Flag, Gamepad2, Layers, Map as MapIcon, Maximize, RotateCcw, RotateCw,
  Save, Settings2, Signal, VideoOff } from 'lucide-vue-next'
import { computed, onMounted, onUnmounted, ref, watch } from 'vue'
import MapView from './MapView.vue'
import { language, noticeText, setLanguage, t } from './language'
import { useOperator } from './operator'
import type { Direction, Grid, Point, Pose, SystemState } from './operator'

const { grid, state, caps, online, simulation, message, request, action, drive, watchCamera } = useOperator()
const tabs = [
  { id: 'map', label: 'Map', icon: MapIcon },
  { id: 'camera', label: 'Camera', icon: Camera },
  { id: 'tasks', label: 'Tasks', icon: ClipboardList },
  { id: 'system', label: 'System', icon: Settings2 },
] as const
type Tab = typeof tabs[number]['id']
type OperationSession = {
  state: 'standby' | 'starting' | 'active' | 'stopping' | 'failed'
  wired: boolean
  maps: string[]
  nonce: string
  idle_remaining_s?: number | null
  reason?: string | null
  map_mode?: 'live' | 'known' | null
  idle_timeout_s?: number
}
// Restore the selected page from browser navigation.
const readTab = () => tabs.find((tab) => '#' + tab.id === location.hash)?.id ?? 'map'
const tab = ref<Tab>(readTab())
const picking = ref<'goal' | 'pose' | 'resume' | null>(null)
const selected = ref<Point | null>(null)
const yaw = ref(0)
const held = ref<Direction | null>(null)
const pending = ref(false)
const cameraFailed = ref(false)
const landscape = window.matchMedia('(orientation: landscape) and (max-height: 700px)')
const useFrames = ref(landscape.matches)
const visible = ref(!document.hidden)
const frameNumber = ref(0)
let cameraTimer: number
// Switch camera delivery mode when the viewport changes.
function onOrientation() { useFrames.value = landscape.matches }

// Request a distinct JPEG and start a timeout for this frame.
function nextFrame() {
  clearTimeout(cameraTimer)
  frameNumber.value++
  cameraTimer = window.setTimeout(cameraError, 2000)
}

// Schedule another still image only after successful loading.
function cameraLoaded() {
  if (!useFrames.value) return
  clearTimeout(cameraTimer)
  // Request the next JPEG only after the previous image loads to avoid a backlog.
  cameraTimer = window.setTimeout(nextFrame, 125)
}

// Handle a missing camera frame and update preview availability.
function cameraError() {
  clearTimeout(cameraTimer)
  cameraFailed.value = true
  cameraTimer = window.setTimeout(() => { cameraFailed.value = false }, 1000)
}
const mapName = ref('')
const savedMaps = ref<string[]>([])
const mapsWithoutPreview = ref<string[]>([])
const resumableMaps = ref<string[]>([])
const activeMap = ref<string | null>(null)
const previewTitle = ref('')
const previewGrid = ref<Grid | null>(null)
const standbyMap = ref<{ name: string; grid: Grid } | null>(null)
const system = ref<SystemState | null>(null)
const session = ref<OperationSession | null>(null)
const sessionSetup = ref(false)
const sessionConfirmed = ref(false)
const sessionMap = ref('')
const sessionPending = ref(false)
const headerHidden = ref(false)
const fullscreenSupported = document.fullscreenEnabled
const pageFullscreen = ref(Boolean(document.fullscreenElement))
let lastScrollY = 0
let driveTimer = 0
let systemTimer = 0
let sessionTimer = 0
let guardResumeTimer: ReturnType<typeof setTimeout> | undefined
let pointer: number | null = null
const activeGoal = new Set(['requested', 'accepted', 'executing', 'cancel_requested'])
const activeExplore = new Set(['selecting', 'goal_in_flight', 'cancelling', 'returning', 'settling', 'saving', 'running'])
const controls = [
  { id: 'forward', label: 'Forward', icon: ArrowUp, pos: 'forward' },
  { id: 'left', label: 'Strafe left', icon: ArrowLeft, pos: 'left' },
  { id: 'right', label: 'Strafe right', icon: ArrowRight, pos: 'right' },
  { id: 'backward', label: 'Backward', icon: ArrowDown, pos: 'backward' },
  { id: 'turn_left', label: 'Rotate left', icon: RotateCcw, pos: 'turn-left' },
  { id: 'turn_right', label: 'Rotate right', icon: RotateCw, pos: 'turn-right' },
] as const

const status = computed(() => state.value?.operator)
const mappingResume = computed(() => state.value?.mapping_resume?.status)
const matchingMap = computed(() => caps.value.resume_mapping && mappingResume.value
  && mappingResume.value !== 'ready')
const sessionIdle = computed(() => session.value?.state === 'standby' || session.value?.state === 'failed')
const defaultMap = computed(() => sessionIdle.value && !previewGrid.value ? standbyMap.value : null)
const sessionNote = computed(() => {
  switch (session.value?.state) {
    case 'active': return t('Operation session active')
    case 'starting': return t('Starting sensors. Keep the rover still.')
    case 'stopping': return t('Ending session. Keep the rover still.')
    case 'failed': return t('Operation session ended with an error')
    case 'standby':
      if (session.value.reason === 'idle_timeout') return t('Session ended due to inactivity')
      if (session.value.reason === 'duration_complete') return t('Session time limit reached')
      return t(session.value.wired ? 'Unplug Ethernet to start a session' : 'Standby preview')
    default: return t(session.value?.wired ? 'Unplug Ethernet to start a session' : 'Standby preview')
  }
})
const remaining = computed(() => session.value?.idle_remaining_s ?? null)
// Convert elapsed seconds into a readable duration.
function formatDuration(seconds: number) {
  return Math.floor(seconds / 60) + ':' + String(seconds % 60).padStart(2, '0')
}
const sessionControlsReady = computed(() => !session.value || session.value.state === 'active')
const navigation = computed(() => state.value?.navigation)
const navigationFailure = computed(() => online.value && (tab.value === 'map' || tab.value === 'tasks')
  ? state.value?.navigation_failure : null)
const failureRecording = computed(() => {
  const failure = navigationFailure.value
  if (!failure) return ''
  switch (failure.recording) {
    case 'pending': return t('Recording navigation failure…')
    case 'saved': return t('Recording saved: {name}', { name: failure.bag ?? '' })
    case 'partial': return t('Partial recording saved: {name}', { name: failure.bag ?? '' })
    default: return t('Navigation recording unavailable.')
  }
})
const exploration = computed(() => state.value?.exploration)
const corridor = computed(() => exploration.value?.corridor)
const guard = computed(() => state.value?.guard)
const guardResume = ref(false)
watch(() => guard.value?.state, (value, old) => {
  if ((old === 'HOLD' || old === 'DETOUR') && value === 'CLEAR') {
    guardResume.value = true
    clearTimeout(guardResumeTimer)
    guardResumeTimer = setTimeout(() => { guardResume.value = false }, 5000)
  } else if (value !== 'CLEAR') {
    guardResume.value = false
  }
})
const guardAlert = computed(() => {
  const value = guard.value
  if (!value?.available) return ''
  if (value.state === 'HOLD') {
    if (value.detour_blocked) return t('Detour failed. Holding until the path is clear.')
    const elapsed = Number(value.hold_s ?? 0)
    if (value.detour_enabled === false || !navigationActive.value) {
      return t('Stopped for {seconds} s. Waiting for the path to clear.', { seconds: Math.floor(elapsed) })
    }
    const remaining = Math.max(0, Math.ceil((value.hold_timeout_s ?? 30) - elapsed))
    if (value.hold_reason === 'route_clearance_unconfirmed' && remaining > 0) {
      return t('Route clearance is unconfirmed. Checking for a detour in {seconds} s.', { seconds: remaining })
    }
    return remaining > 0
      ? t('Obstacle ahead. Stopped. Checking for a detour in {seconds} s.', { seconds: remaining })
      : t('Stopped for {seconds} s. Waiting for a safe detour.', { seconds: Math.floor(elapsed) })
  }
  if (value.state === 'DETOUR') return t('Following a detour to the original goal.')
  if (value.state === 'CLEAR' && guardResume.value && (navigationActive.value || explorationActive.value)) {
    return t('Obstacle cleared. Resuming the original goal.')
  }
  return ''
})
const navigationActive = computed(() => activeGoal.has(navigation.value?.status ?? ''))
const explorationActive = computed(() => activeExplore.has(exploration.value?.status ?? ''))
const estopped = computed(() => status.value?.mode === 'emergency_stop')
const explorationSearchNotice = computed(() => {
  const current = exploration.value
  if (!online.value || !sessionControlsReady.value || estopped.value || caps.value.corridor
      || current?.status !== 'selecting') return ''
  return t(current.reason === 'waiting_for_navigation_inputs'
    ? 'Waiting for navigation inputs' : 'Searching for the next exploration goal…')
})
const motorLabel = computed(() => t(simulation.value ? 'Simulation' : !status.value?.motor_available
  ? 'Unavailable' : status.value.hardware ? 'Hardware mode' : 'Dry run'))
const manualReady = computed(() => online.value && caps.value.manual && status.value?.manual_available
  && sessionControlsReady.value && !estopped.value && !explorationActive.value && !navigationActive.value)
const obstacleTestReady = computed(() => !caps.value.forward_test_goal_m
  || (guard.value?.available && guard.value.state === 'HOLD' && (guard.value.nearest_m ?? 0) >= .30))
// Use backend readiness as well as page state. The server checks again when the goal arrives.
const canStart = computed(() => online.value && status.value?.autonomy_ready
  && sessionControlsReady.value && !navigationActive.value && !explorationActive.value && !pending.value)
const motionBusy = computed(() => navigationActive.value || explorationActive.value || held.value !== null
  || status.value?.mode === 'manual' || status.value?.mode === 'autonomous')
const canSelectGoal = computed(() => online.value && caps.value.navigation && grid.value
  && sessionControlsReady.value && !motionBusy.value && !matchingMap.value
  && (!caps.value.navigation_window || status.value?.localized))
const positioningNotice = computed(() => {
  if (!online.value || session.value?.state !== 'active' || !caps.value.navigation || !status.value
      || estopped.value) return ''
  if (status.value.needs_initial_pose) return t('Set the initial position and heading on the saved map')
  if (status.value.waiting_for_lidar) return t('Navigation paused while lidar data recovers')
  if (status.value.waiting_for_pose) return t('Navigation paused while localization recovers')
  if (!status.value.localized) return t('Waiting for a fresh robot position')
  if (!navigationActive.value) {
    if (status.value.map_match === 'mismatch') {
      return t('Lidar does not match the saved map. Select the correct map or re-set the initial pose.')
    }
    if (status.value.map_match === 'insufficient') {
      return t('Not enough lidar features to verify this map. Re-set the initial pose or select another map.')
    }
    if (status.value.map_match === 'checking') {
      return t('Checking the saved map against live lidar. Keep the rover still.')
    }
  }
  return ''
})
const goalStartNotice = computed(() => {
  if (positioningNotice.value) return positioningNotice.value
  if (canStart.value || !online.value || !status.value || estopped.value) return ''
  if (!status.value.lidar_ready) return t('Lidar data is unavailable.')
  if (!status.value.motor_available) return t('The motor bridge is unavailable.')
  if (status.value.navigation_server_ready === false) return t('Nav2 is unavailable')
  return ''
})
const previewActive = computed(() => tab.value === 'camera' && visible.value && online.value && state.value?.camera?.available)
const cameraReady = computed(() => previewActive.value && !cameraFailed.value)
const pickingPose = computed(() => picking.value === 'pose' || picking.value === 'resume')
const previewPose = computed<Pose | null>(() => {
  const map = previewGrid.value ?? grid.value
  if (!pickingPose.value || !selected.value || !map
      || !Number.isFinite(yaw.value) || Math.abs(yaw.value) > 180) return null
  return { ...selected.value, yaw: yaw.value * Math.PI / 180 + map.origin.yaw }
})
const goalVisible = computed(() => previewGrid.value || pickingPose.value
  ? null : selected.value ?? navigation.value?.target ?? null)
const battery = computed(() => {
  const voltage = state.value?.battery?.voltage_v
  if (voltage != null && state.value?.battery?.status === 'valid') return voltage.toFixed(2) + ' V'
  return state.value?.battery_percent != null ? state.value.battery_percent + '%' : t('Unavailable')
})
const batteryLabel = computed(() => t(state.value?.battery_percent != null ? 'Battery' : 'Battery voltage'))
const taskLabel = computed(() => explorationActive.value ? friendly(exploration.value?.status)
  : navigationActive.value ? friendly(navigation.value?.status) : t('Idle'))
const serverIssue = computed(() => status.value?.fault ? friendly(status.value.fault) : '')
const livePose = computed(() => status.value?.localized ? state.value?.pose ?? null : null)
const goalOffset = computed(() => {
  const pose = livePose.value
  const point = selected.value
  const window = caps.value.navigation_window
  if (picking.value !== 'goal' || !window || !pose || !point) return null
  const dx = point.x - pose.x
  const dy = point.y - pose.y
  const forward = dx * Math.cos(pose.yaw) + dy * Math.sin(pose.yaw)
  const lateral = -dx * Math.sin(pose.yaw) + dy * Math.cos(pose.yaw)
  return {
    forward, lateral, maxDistance: window.max_distance_m,
    valid: forward >= window.min_forward_m && Math.abs(lateral) <= window.max_lateral_m
      && Math.hypot(dx, dy) <= window.max_distance_m,
  }
})
const route = computed(() => corridor.value?.route ?? state.value?.path ?? [])
const corridorLabel = computed(() => {
  switch (corridor.value?.phase) {
    case 'prechecked': return t(caps.value.precheck_only ? 'Precheck passed' : 'Precheck passed · Ready for release')
    case 'released': return t(exploration.value?.status === 'returning' ? 'Returning to the start' : 'Supervised exploration')
    case 'hold': return t('Obstacle detected · Holding position')
    case 'awaiting_confirmation': return t(corridor.value.route ? 'Review the new route before confirming' : 'Waiting for a safe detour')
    case 'fault': return t('Stopped · {reason}', { reason: friendly(corridor.value.fault) })
    default: return exploration.value?.saved_map ? t('Map saved') : friendly(exploration.value?.reason ?? exploration.value?.status)
  }
})

// Turn a backend status or error into a localized message.
function friendly(value?: string | null) {
  return t(value ? value[0].toUpperCase() + value.slice(1).replaceAll('_', ' ') : 'Idle')
}

// Change the active panel and update browser navigation.
function selectTab(value: Tab) {
  releaseDrive()
  tab.value = value
  headerHidden.value = false
  if (location.hash !== '#' + value) location.hash = value
}

// Follow browser back and forward navigation between panels.
function onHash() { tab.value = readTab() }
// Release held controls when the page becomes hidden.
function onHidden() {
  if (document.hidden) releaseDrive()
  visible.value = !document.hidden
  watchCamera(tab.value === 'camera' && !document.hidden)
}

// Hide the header when scrolling down and restore it near the top or on upward scroll.
function onScroll() {
  const top = window.scrollY
  if (pageFullscreen.value || top <= 8) headerHidden.value = false
  else if (top > lastScrollY + 6) headerHidden.value = true
  else if (top < lastScrollY - 6) headerHidden.value = false
  lastScrollY = top
}

// Synchronize the page with the browser's fullscreen state.
function onFullscreenChange() {
  pageFullscreen.value = Boolean(document.fullscreenElement)
  headerHidden.value = false
  lastScrollY = window.scrollY
}

// Request fullscreen display for the operator interface.
async function enterFullscreen() {
  releaseDrive()
  try {
    await document.documentElement.requestFullscreen({ navigationUI: 'hide' })
  } catch {
    return
  }
}

// Send a held direction repeatedly while manual control is available.
function startDrive(direction: Direction, event?: PointerEvent) {
  if (!manualReady.value || held.value) return
  if (event) {
    if (event.button !== 0) return
    event.preventDefault()
    pointer = event.pointerId
    ;(event.currentTarget as HTMLButtonElement).setPointerCapture(pointer)
  }
  held.value = direction
  message.value = ''
  drive(direction)
  driveTimer = window.setInterval(() => drive(direction), 100)
}

// Cancel the repeat timer and send a stop for the held direction.
function releaseDrive(event?: PointerEvent) {
  if (event && event.pointerId !== pointer) return
  pointer = null
  window.clearInterval(driveTimer)
  if (!held.value) return
  held.value = null
  drive('stop')
}

// Manage pending actions and display errors from a failed request.
async function run(job: () => Promise<unknown>) {
  if (pending.value) return
  pending.value = true
  message.value = ''
  try { await job() } catch (error) { message.value = (error as Error).message }
  finally { pending.value = false }
}

// Prepare the map to pick a destination or an initial pose.
function startPick(kind: 'goal' | 'pose') {
  previewGrid.value = null
  previewTitle.value = ''
  picking.value = kind
  const distance = kind === 'goal'
    ? caps.value.forward_test_goal_m ?? (caps.value.navigation_window ? .5 : undefined)
    : undefined
  const pose = livePose.value
  selected.value = distance !== undefined && pose
    ? { x: pose.x + distance * Math.cos(pose.yaw), y: pose.y + distance * Math.sin(pose.yaw) }
    : null
  selectTab('map')
}

// Clear the preview and its pending selection.
function closePreview() {
  previewGrid.value = null
  previewTitle.value = ''
  picking.value = null
  selected.value = null
}

// Send the chosen position to the endpoint for the current picking mode.
async function sendTarget() {
  if (!selected.value) return
  if (picking.value === 'goal' && (!canStart.value || !obstacleTestReady.value || goalOffset.value?.valid === false)) return
  const point = { ...selected.value }
  // The same picker handles initial poses, checkpoint alignment and ordinary destinations.
  const pose = previewPose.value
  if (pickingPose.value && !pose) return
  await run(async () => {
    if (pose) {
      if (picking.value === 'resume') {
        await action('/api/operator/maps/' + encodeURIComponent(previewTitle.value) + '/resume', pose)
        closePreview()
      } else {
        await action('/api/operator/initial-pose', pose)
        message.value = 'Initial pose sent. Waiting for localization.'
      }
    } else if (simulation.value) {
      await action('/api/command', { action: 'target', x: point.x / 0.1, y: point.y / 0.1 })
      await action('/api/command', { action: 'navigate' })
    } else {
      await action('/api/robot/navigate', point)
    }
    selected.value = null
    picking.value = null
  })
}

// Cancel the outstanding navigation request.
function navCancel() {
  void run(() => simulation.value ? action('/api/command', { action: 'cancel' }) : action('/api/robot/cancel'))
}

// Send a start, pause or stop request for exploration.
function explore(command: 'start' | 'pause' | 'stop') {
  const sim = { start: 'explore_start', pause: 'explore_pause', stop: 'explore_stop' }
  void run(() => simulation.value ? action('/api/command', { action: sim[command] })
    : action('/api/robot/explore', { action: command }))
}

// Submit the selected corridor trial action.
function corridorAction(command: 'precheck' | 'release' | 'confirm_detour') {
  void run(() => action('/api/robot/explore', {
    action: command, route_revision: command === 'confirm_detour' ? corridor.value?.route_revision : null,
  }))
}

// Request an emergency stop or the selected reset action.
async function emergency(reset = false) {
  releaseDrive()
  if (reset && !window.confirm(t('Reset the emergency stop? Keep the rover area clear.'))) return
  try {
    const result = simulation.value ? await action('/api/command', { action: reset ? 'reset' : 'estop' })
      : await action('/api/operator/estop' + (reset ? '/reset' : ''))
    if (typeof result.message === 'string') message.value = result.message
  } catch (error) { message.value = (error as Error).message }
}

// Refresh the saved map list and available checkpoints.
async function refreshMaps() {
  if (caps.value.maps && online.value) {
    const library = await request<{ maps: string[]; without_preview?: string[]; active_map?: string | null;
      resumable?: string[] }>('/api/operator/maps')
    savedMaps.value = library.maps
    mapsWithoutPreview.value = library.without_preview ?? []
    resumableMaps.value = library.resumable ?? []
    activeMap.value = library.active_map ?? null
  }
}

// Save the current map and refresh the library.
function saveMap() {
  void run(async () => {
    const result = await action('/api/operator/maps', { name: mapName.value.trim() || null })
    mapName.value = ''
    await refreshMaps()
    message.value = 'Saved ' + result.name
  })
}

// Load a preview and optionally prepare to align a checkpoint.
function openSaved(name: string, resume = false) {
  void run(async () => {
    previewGrid.value = await request<Grid>('/api/operator/maps/' + encodeURIComponent(name))
    previewTitle.value = name
    picking.value = resume ? 'resume' : null
    if (resume) yaw.value = 0
    selected.value = null
    selectTab('map')
  })
}

// Accept the alignment after reviewing the restored map.
function confirmMapping() {
  void run(() => action('/api/operator/maps/confirm-resume'))
}

// Select a stored map for localization.
function useSaved(name: string) {
  void run(async () => {
    await action('/api/operator/maps/' + encodeURIComponent(name) + '/load')
    startPick('pose')
    message.value = 'Map loaded. Select the rover’s initial pose.'
  })
}

// Remove the chosen map and update the displayed list.
function deleteSaved(name: string) {
  if (!window.confirm(t('Permanently delete map “{name}”?', { name }))) return
  void run(async () => {
    await action('/api/operator/maps/' + encodeURIComponent(name) + '/delete')
    if (previewTitle.value === name) closePreview()
    await refreshMaps()
    message.value = t('Map deleted.')
  })
}

// Refresh the system panel with backend diagnostics.
async function refreshSystem() {
  if (tab.value !== 'system' || !online.value || simulation.value) return
  try { system.value = await request<SystemState>('/api/operator/system') }
  catch { system.value = null }
}

// Read operation state and update the standby controls.
async function refreshSession() {
  try {
    session.value = await request<OperationSession>('/api/operator/session')
  } catch {
    // Local operator builds can run without the board's session supervisor.
  }
}

// Start or end a managed operation and refresh the page state.
async function changeSession(action: 'start' | 'end') {
  const current = session.value
  if (!current || sessionPending.value) return
  releaseDrive()
  message.value = ''
  sessionPending.value = true
  try {
    const response = await fetch('/api/operator/session', {
      method: 'POST',
      body: new URLSearchParams({ action, nonce: current.nonce,
        ready: sessionConfirmed.value ? 'yes' : '', map: sessionMap.value }),
    })
    const result = await response.json()
    if (!response.ok) throw new Error(result.detail || `Request failed (${response.status})`)
    session.value = { ...current, state: result.state }
    closePreview()
    sessionSetup.value = sessionConfirmed.value = false
  } catch (error) {
    message.value = (error as Error).message
  } finally {
    await refreshSession()
    sessionPending.value = false
  }
}

watch([tab, online], () => {
  releaseDrive()
  if (tab.value === 'system') void refreshSystem()
  if (tab.value === 'tasks' && online.value) void refreshMaps().catch((error) => { message.value = error.message })
})
watch(tab, (value) => watchCamera(value === 'camera' && !document.hidden), { immediate: true })
// Fetch the last saved map for standby and ignore a late reply if the user changes views.
watch([tab, online, sessionIdle], async ([page, connected, idle], _, onCleanup) => {
  standbyMap.value = null
  if (page !== 'map' || !connected || !idle) return
  let current = true
  onCleanup(() => { current = false })
  const saved = await request<{ name: string; grid: Grid } | null>('/api/operator/latest-map').catch(() => null)
  if (current && saved?.grid) standbyMap.value = saved
})
watch(manualReady, (ready) => { if (!ready) releaseDrive() })
watch([previewActive, useFrames, () => state.value?.camera?.generation], () => {
  clearTimeout(cameraTimer)
  cameraFailed.value = false
})
watch([cameraReady, useFrames, () => state.value?.camera?.generation], ([ready, frames]) => {
  if (ready && frames) nextFrame()
})
onMounted(() => {
  lastScrollY = window.scrollY
  window.addEventListener('hashchange', onHash)
  window.addEventListener('scroll', onScroll, { passive: true })
  window.addEventListener('blur', releaseDriveOnBlur)
  window.addEventListener('pagehide', releaseDriveOnBlur)
  document.addEventListener('visibilitychange', onHidden)
  landscape.addEventListener('change', onOrientation)
  document.addEventListener('fullscreenchange', onFullscreenChange)
  systemTimer = window.setInterval(refreshSystem, 2500)
  void refreshSession().then(() => {
    if (session.value) sessionTimer = window.setInterval(() => {
      if (!sessionPending.value) void refreshSession()
    }, 1000)
  })
})
// Stop held manual input when the browser loses focus.
function releaseDriveOnBlur() { releaseDrive() }
onUnmounted(() => {
  clearTimeout(guardResumeTimer)
  releaseDrive()
  window.removeEventListener('hashchange', onHash)
  window.removeEventListener('scroll', onScroll)
  window.removeEventListener('blur', releaseDriveOnBlur)
  window.removeEventListener('pagehide', releaseDriveOnBlur)
  document.removeEventListener('visibilitychange', onHidden)
  clearTimeout(cameraTimer)
  landscape.removeEventListener('change', onOrientation)
  document.removeEventListener('fullscreenchange', onFullscreenChange)
  window.clearInterval(systemTimer)
  window.clearInterval(sessionTimer)
})
</script>

<template>
  <div class="workspace" :class="{ 'header-hidden': headerHidden, 'camera-view': tab === 'camera' }">
    <header class="topbar">
      <a class="brand" href="#map" @click="selectTab('map')">
        <span class="brand-icon"><Bot :size="24" :stroke-width="2.1" /></span>
        <span>{{ t('Rover Explorer') }}</span>
      </a>
      <nav class="top-nav" :aria-label="t('Primary navigation')">
        <a v-for="item in tabs" :key="item.id" :href="'#' + item.id"
          :class="{ current: tab === item.id }" :aria-current="tab === item.id ? 'page' : undefined"
          @click="selectTab(item.id)"><component :is="item.icon" :size="17" />{{ t(item.label) }}</a>
      </nav>
      <div class="top-actions">
        <span class="connection"><i class="status-dot" :class="{ on: online }"></i>{{ t(simulation && online ? 'Simulation' : online ? 'Online' : 'Offline') }}</span>
        <div class="language-switch" role="group" :aria-label="t('Interface language')">
          <button type="button" lang="zh-CN" :aria-pressed="language === 'zh'" @click="setLanguage('zh')">ZH</button>
          <button type="button" lang="en" :aria-pressed="language === 'en'" @click="setLanguage('en')">EN</button>
        </div>
        <button v-if="fullscreenSupported && !pageFullscreen" class="page-fullscreen" type="button"
          :aria-label="t('Enter fullscreen')" @click="enterFullscreen">
          <Maximize :size="17" />
        </button>
        <button class="estop" type="button" :disabled="session?.state === 'standby' || !online || (!caps.operator && !simulation)" @click="emergency()">
          <CircleStop :size="18" /><span>{{ t('E-stop') }}</span>
        </button>
      </div>
    </header>

    <main>
      <div v-if="estopped" class="alert emergency" role="status">
        <CircleStop :size="17" /><span>{{ t('Emergency stop is latched.') }}</span>
        <span v-if="session?.state === 'standby'">{{ t('Start a session to reset the emergency stop.') }}</span>
        <button v-else type="button" class="button" @click="emergency(true)">{{ t('Reset E-stop') }}</button>
      </div>
      <div v-if="(message && message !== navigationFailure?.reason) || serverIssue" class="alert" role="status">
        <Activity :size="16" /><span>{{ message && message !== navigationFailure?.reason ? noticeText(message) : serverIssue }}</span>
        <button v-if="message && message !== navigationFailure?.reason" type="button" class="button ghost" @click="message = ''">{{ t('Dismiss') }}</button>
      </div>
      <div v-if="navigationFailure" class="alert guard" role="alert">
        <Activity :size="16" />
        <span><strong>{{ t('Navigation failure') }}</strong> · {{ t(navigationFailure.reason) }}<br />
          {{ failureRecording }}</span>
      </div>
      <div v-if="guardAlert" class="alert guard" role="status">
        <Activity :size="16" /><span>{{ guardAlert }}</span>
      </div>
      <div v-if="positioningNotice && picking !== 'goal'" class="alert" role="status">
        <Crosshair :size="17" /><span>{{ positioningNotice }}</span>
      </div>
      <div v-if="session" class="session-bar">
        <div class="button-row">
          <span class="panel-note" role="status">{{ sessionNote }}</span>
          <span v-if="remaining !== null && session.state === 'active'" class="panel-note">
            {{ t('Idle timeout in {time}', { time: formatDuration(remaining) }) }}
          </span>
          <button v-if="sessionIdle && !sessionSetup" class="button primary"
            :disabled="session.wired || sessionPending" @click="sessionSetup = true">{{ t('Start session') }}</button>
          <button v-if="session.state === 'starting' || session.state === 'active'" class="button outline"
            :disabled="sessionPending" @click="changeSession('end')">{{ t('End session') }}</button>
        </div>
        <p v-if="session.state === 'active' && session.map_mode === 'live' && remaining !== null && remaining <= 60"
          class="panel-note" role="status">{{ t('Save your map before the session ends') }}</p>
        <form v-if="sessionIdle && sessionSetup" class="button-row session-setup"
          @submit.prevent="changeSession('start')">
          <label>{{ t('Session map') }} <select v-model="sessionMap">
            <option value="">{{ t('Live SLAM') }}</option>
            <option v-for="name in session.maps" :key="name" :value="name">{{ name }}</option>
          </select></label>
          <span v-if="session.idle_timeout_s !== undefined" class="panel-note">
            {{ t('Ends after {time} of inactivity', { time: formatDuration(session.idle_timeout_s) }) }}
          </span>
          <label><input v-model="sessionConfirmed" type="checkbox">
            {{ t('Rover parked, route clear and power switch within reach') }}</label>
          <button class="button primary" type="submit"
            :disabled="session.wired || !sessionConfirmed || sessionPending">{{ t('Start session') }}</button>
          <button class="button ghost" type="button"
            @click="sessionSetup = sessionConfirmed = false">{{ t('Cancel') }}</button>
        </form>
      </div>

      <div v-if="tab === 'map' || tab === 'camera'" class="overview"
        :class="{ 'camera-page': tab === 'camera', 'manual-map': tab === 'map' && caps.manual }">
        <div v-if="tab === 'map'" class="map-column">
          <div class="section-heading">
            <div><h1>{{ t(defaultMap ? 'Last saved map' : 'Live map') }}</h1><span class="subtitle">{{ t(previewTitle || defaultMap ? 'Saved map preview' : 'SLAM & navigation') }}</span></div>
            <button v-if="previewGrid" class="button soft" @click="closePreview">{{ t(sessionIdle ? 'Back to standby map' : 'Back to live map') }}</button>
            <span v-else-if="!defaultMap" class="live-pill" :class="{ quiet: !online || !grid }"><Signal :size="14" />{{ t(online && grid ? 'Live' : 'Waiting') }}</span>
          </div>
          <div v-if="explorationSearchNotice" class="alert" role="status">
            <Compass :size="16" aria-hidden="true" /><span>{{ explorationSearchNotice }}</span>
          </div>
          <MapView :grid="previewGrid ?? defaultMap?.grid ?? grid" :pose="previewGrid || defaultMap ? null : livePose" :target="defaultMap ? null : goalVisible"
            :preview-pose="defaultMap ? null : previewPose"
            :path="previewGrid || defaultMap ? [] : route" :scan="previewGrid || defaultMap ? [] : state?.scan?.points ?? []"
            :show-scan="mappingResume === 'verify'"
            :picking="picking !== null && !defaultMap" :title="previewTitle || defaultMap?.name || t('SLAM map')" :active="online && !defaultMap && (!previewGrid || picking === 'resume')"
            @pick="selected = $event; message = ''" @invalid="message = 'Select a known free cell.'" />
          <div v-if="picking" class="selection panel">
            <div><strong>{{ t(picking === 'goal' ? 'Navigation target' : 'Initial pose') }}</strong>
              <span>{{ selected ? selected.x.toFixed(2) + ' m, ' + selected.y.toFixed(2) + ' m' : t('Tap a free area on the map') }}</span></div>
            <label v-if="pickingPose">{{ t('Heading °') }} <input v-model.number="yaw" type="number"
              min="-180" max="180" step="5" aria-describedby="map-heading-guide" /></label>
            <span v-if="pickingPose" id="map-heading-guide" class="heading-guide">
              {{ t('Rover nose on the map · 0° → · 90° ↑ · ±180° ← · −90° ↓') }}
              {{ t('The white arrow in the purple marker previews the heading.') }}
            </span>
            <span v-if="picking === 'goal' && caps.forward_test_goal_m && !obstacleTestReady">
              {{ t(guard?.state === 'HOLD' && guard.available
                ? 'Move the obstacle farther from the rover before starting' : 'Place the obstacle in front and wait for HOLD') }}
            </span>
            <div v-if="goalOffset">
              <span>{{ t('From the current rover: {forward} cm forward, {lateral} cm sideways', {
                forward: Math.round(goalOffset.forward * 100), lateral: Math.round(Math.abs(goalOffset.lateral) * 100),
              }) }}</span>
              <span v-if="!goalOffset.valid">{{ t('Choose 20–{limit} cm ahead with at most 16 cm sideways offset', {
                limit: Math.round(goalOffset.maxDistance * 100),
              }) }}</span>
            </div>
            <span v-if="picking === 'goal' && goalStartNotice" role="status">{{ goalStartNotice }}</span>
            <button type="button" class="button primary"
              :disabled="!selected || pending || (pickingPose && !previewPose) || (picking === 'goal' && (!canStart || !obstacleTestReady || goalOffset?.valid === false))"
              @click="sendTarget">{{ t(picking === 'resume' ? 'Match saved map' : picking === 'pose' ? 'Set pose' : 'Start navigation') }}</button>
            <button v-if="picking === 'goal' && caps.known_map && positioningNotice" type="button" class="button soft"
              :disabled="!online || motionBusy || pending" @click="startPick('pose')">{{ t('Set initial pose') }}</button>
            <button type="button" class="button ghost" @click="closePreview">{{ t('Cancel') }}</button>
          </div>
          <div v-else-if="matchingMap && !previewGrid" class="selection panel" role="status">
            <span>{{ t(mappingResume === 'verify' ? 'Check that the scan and rover position align with the saved map.'
              : mappingResume === 'failed' ? 'Map matching failed. Select the saved map and a starting pose again.'
                : 'Matching the saved map. Keep the rover still.') }}</span>
            <span v-if="state?.mapping_resume?.reason">{{ t(state.mapping_resume.reason) }}</span>
            <button v-if="mappingResume === 'verify'" type="button" class="button primary"
              :disabled="pending || !online || !livePose || !state?.scan?.points.length || motionBusy || estopped"
              @click="confirmMapping">
              {{ t('Confirm alignment and continue') }}
            </button>
          </div>
          <section v-else-if="caps.corridor && !previewGrid" class="panel content-panel supervised">
            <div class="panel-heading"><h2><Compass :size="19" />{{ t('Supervised corridor') }}</h2><span class="panel-note">{{ corridorLabel }}</span></div>
            <div class="button-row">
              <button type="button" class="button soft" :disabled="!online || pending || explorationActive || estopped"
                @click="corridorAction('precheck')">{{ t('Precheck') }}</button>
              <button v-if="!caps.precheck_only" type="button" class="button primary"
                :disabled="!online || pending || estopped || corridor?.phase !== 'prechecked'"
                @click="corridorAction('release')">{{ t('Allow release') }}</button>
              <button v-if="corridor?.phase === 'awaiting_confirmation'" class="button outline"
                :disabled="!online || pending || corridor.route_revision == null"
                @click="corridorAction('confirm_detour')">{{ t('Confirm detour') }}</button>
              <button v-if="explorationActive || exploration?.status === 'paused'" class="button outline"
                @click="explore('stop')">{{ t('Stop') }}</button>
            </div>
          </section>
          <div v-else-if="!previewGrid && !defaultMap" class="shortcuts">
            <button v-if="caps.navigation" class="button primary" :disabled="!canSelectGoal"
              @click="startPick('goal')"><Flag :size="17" />{{ t(caps.forward_test_goal_m ? 'Select 1 m ahead'
                : caps.navigation_window ? 'Select 0.5 m ahead' : 'Select target') }}</button>
            <button v-if="caps.known_map" class="button soft" :disabled="!online || !grid || motionBusy"
              @click="startPick('pose')"><Crosshair :size="17" />{{ t('Set initial pose') }}</button>
            <button v-if="caps.exploration && !explorationActive" class="button soft" :disabled="!canStart"
              @click="explore('start')"><Compass :size="17" />{{ t(exploration?.status === 'paused' ? 'Resume exploration' : 'Start exploration') }}</button>
            <button v-if="explorationActive" class="button soft" :disabled="exploration?.status === 'cancelling'"
              @click="explore('pause')">{{ t('Pause exploration') }}</button>
            <button v-if="explorationActive || exploration?.status === 'paused'" class="button outline"
              @click="explore('stop')">{{ t('Stop exploration') }}</button>
            <button v-if="navigationActive && !explorationActive" class="button outline"
              @click="navCancel">{{ t('Cancel navigation') }}</button>
            <button class="button ghost" @click="selectTab('tasks')">{{ t('Tasks') }} <ChevronRight :size="16" /></button>
          </div>
        </div>

        <div class="detail-column">
          <div v-if="tab === 'camera'" class="section-heading"><div><h1>{{ t('Camera') }}</h1><span class="subtitle">{{ t('USB camera preview') }}</span></div></div>
          <section v-if="tab === 'camera'" class="panel camera-panel" aria-labelledby="camera-title">
            <div class="panel-heading"><h2 id="camera-title"><Camera :size="18" />{{ t('Live camera') }}</h2>
              <span class="panel-note">{{ t(cameraReady ? 'Streaming' : 'Unavailable') }}</span>
            </div>
            <div class="video">
              <img v-if="cameraReady" :key="String(state?.camera?.generation) + useFrames"
                :src="useFrames ? '/api/robot/camera/frame.jpg?n=' + frameNumber : '/api/robot/camera/stream'"
                :alt="t('Live USB camera')" @load="cameraLoaded" @error="cameraError" />
              <div v-else class="no-video"><VideoOff :size="27" :stroke-width="1.5" /><span>{{ t('Camera unavailable') }}</span>
                <button v-if="cameraFailed && state?.camera?.available" class="button small" @click="cameraFailed = false">{{ t('Retry stream') }}</button>
              </div>
            </div>
          </section>

          <section v-if="tab === 'map' && caps.manual" class="panel drive-panel">
            <div class="panel-heading"><h2><Gamepad2 :size="19" />{{ t('Manual control') }}</h2><span class="panel-note">{{ t(manualReady ? 'Hold to move' : 'Unavailable') }}</span></div>
            <div class="drive-pad" :aria-label="t('Press and hold a direction')">
              <button v-for="control in controls" :key="control.id" type="button" :aria-label="t(control.label)"
                :disabled="!manualReady" :class="[control.pos, { held: held === control.id }]"
                @pointerdown="startDrive(control.id, $event)" @pointerup="releaseDrive($event)"
                @pointercancel="releaseDrive($event)" @lostpointercapture="releaseDrive($event)"
                @keydown.space.prevent="startDrive(control.id)" @keyup.space.prevent="releaseDrive()"
                @keydown.enter.prevent="startDrive(control.id)" @keyup.enter.prevent="releaseDrive()"
                @contextmenu.prevent>
                <component :is="control.icon" :size="21" />
              </button>
              <div class="drive-center"><Crosshair :size="21" /></div>
            </div>
            <p class="camera-note">{{ t('Release to stop.') }}</p>
          </section>

          <section v-if="tab === 'map'" class="panel status-panel">
            <div class="panel-heading"><h2><Activity :size="18" />{{ t('Robot status') }}</h2>
              <span class="panel-note">{{ t(simulation ? 'Simulation' : online ? 'Connected' : 'Offline') }}</span>
            </div>
            <dl class="telemetry">
              <div><dt>{{ t('Mode') }}</dt><dd>{{ status ? friendly(status.mode) : '—' }}</dd></div>
              <div><dt>{{ t('Localization') }}</dt><dd>{{ t(status?.localized ? 'Ready' : 'Unavailable') }}</dd></div>
              <div><dt>{{ t('Lidar') }}</dt><dd>{{ t(status?.lidar_ready ? 'Ready' : 'Unavailable') }}</dd></div>
              <div><dt>{{ batteryLabel }}</dt><dd>{{ battery }}</dd></div>
              <div><dt>{{ t('Motion') }}</dt><dd>{{ motorLabel }}</dd></div>
              <div><dt>{{ t('Task') }}</dt><dd>{{ taskLabel }}</dd></div>
            </dl>
          </section>
        </div>
      </div>

      <template v-if="tab === 'tasks'">
        <div class="section-heading"><div><h1>{{ t('Tasks') }}</h1><span class="subtitle">{{ t('Navigation, exploration and maps') }}</span></div></div>
        <div class="page-grid">
          <section class="panel content-panel">
            <div class="panel-heading"><h2><Flag :size="18" />{{ t('Navigation') }}</h2><span class="panel-note" role="status">{{ friendly(navigation?.status) }}</span></div>
            <p v-if="navigation?.target" class="panel-copy">{{ t('Target') }} {{ navigation.target.x.toFixed(2) }} m, {{ navigation.target.y.toFixed(2) }} m</p>
            <p v-if="navigation?.distance_remaining_m != null" class="panel-copy">{{ t('{distance} m remaining', { distance: navigation.distance_remaining_m.toFixed(2) }) }}</p>
            <div class="button-row">
              <button class="button primary" :disabled="!canSelectGoal" @click="startPick('goal')">{{ t('Select target') }}</button>
              <button class="button outline" :disabled="!navigationActive || explorationActive" @click="navCancel">{{ t('Cancel navigation') }}</button>
            </div>
          </section>
          <section v-if="caps.corridor" class="panel content-panel">
            <div class="panel-heading"><h2><Compass :size="19" />{{ t('Supervised corridor') }}</h2></div>
            <p class="panel-copy" role="status">{{ corridorLabel }}</p>
            <div class="button-row"><button class="button soft" @click="selectTab('map')">{{ t('Open corridor controls') }}</button></div>
          </section>
          <section v-else class="panel content-panel">
            <div class="panel-heading"><h2><Compass :size="19" />{{ t('Auto exploration') }}</h2><span class="panel-note" role="status">{{ friendly(exploration?.status) }}</span></div>
            <p v-if="exploration?.reason" class="panel-copy">{{ friendly(exploration.reason) }}</p>
            <div class="button-row">
              <button class="button primary" :disabled="!caps.exploration || !canStart" @click="explore('start')">{{ t(exploration?.status === 'paused' ? 'Resume' : 'Start exploration') }}</button>
              <button class="button soft" :disabled="!explorationActive || exploration?.status === 'cancelling'" @click="explore('pause')">{{ t('Pause') }}</button>
              <button class="button outline" :disabled="!explorationActive && exploration?.status !== 'paused'" @click="explore('stop')">{{ t('Stop') }}</button>
            </div>
          </section>
          <section class="panel content-panel wide">
            <div class="panel-heading"><h2><Layers :size="18" />{{ t('Saved maps') }}</h2></div>
            <form class="button-row save-form" @submit.prevent="saveMap">
              <label>{{ t('Map name') }} <input v-model="mapName" maxlength="48" :placeholder="t('Optional')" :disabled="!caps.maps" /></label>
              <button class="button primary" :disabled="!caps.maps || !online || !grid || pending || motionBusy || matchingMap"><Save :size="16" />{{ t('Save live map') }}</button>
            </form>
            <p v-if="!caps.maps" class="panel-copy">{{ t('Map storage requires operator mode on the rover.') }}</p>
            <p v-else-if="!savedMaps.length" class="panel-copy">{{ t('No saved maps.') }}</p>
            <ul v-else class="map-list">
              <li v-for="name in savedMaps" :key="name"><span>{{ name }}</span><div class="button-row">
                <button v-if="!mapsWithoutPreview.includes(name)" class="button soft" :disabled="pending" @click="openSaved(name)">{{ t('Preview') }}</button>
                <button v-if="caps.resume_mapping && resumableMaps.includes(name)" class="button outline"
                  :disabled="pending || motionBusy || !online || estopped" @click="openSaved(name, true)">{{ t('Continue mapping') }}</button>
                <button v-if="caps.known_map" class="button outline" :disabled="pending || motionBusy || !online" @click="useSaved(name)">{{ t('Load for navigation') }}</button>
                <span v-if="name === activeMap" class="panel-note">{{ t('Map currently in use') }}</span>
                <button v-else type="button" class="button outline" :disabled="pending || motionBusy || !online"
                  @click="deleteSaved(name)">{{ t('Delete') }}</button>
              </div></li>
            </ul>
          </section>
        </div>
      </template>

      <template v-if="tab === 'system'">
        <div class="section-heading"><div><h1>{{ t('System') }}</h1><span class="subtitle">{{ t('Rover health and ROS diagnostics') }}</span></div></div>
        <div class="page-grid">
          <section class="panel content-panel">
            <div class="panel-heading"><h2><Activity :size="18" />{{ t('System status') }}</h2></div>
            <dl class="telemetry"><div><dt>{{ t('Uptime') }}</dt><dd>{{ status ? t('{minutes} min', { minutes: Math.floor(status.uptime_s / 60) }) : '—' }}</dd></div>
              <div><dt>{{ t('Connection') }}</dt><dd>{{ t(online ? 'Online' : 'Offline') }}</dd></div>
              <div><dt>{{ t('Motion') }}</dt><dd>{{ motorLabel }}</dd></div><div><dt>{{ batteryLabel }}</dt><dd>{{ battery }}</dd></div>
              <div><dt>{{ t('Mapping') }}</dt><dd>{{ t(caps.known_map ? 'Known map' : grid ? 'Live SLAM' : 'Waiting') }}</dd></div>
            </dl>
          </section>
          <section class="panel content-panel">
            <div class="panel-heading"><h2><Settings2 :size="18" />{{ t('ROS nodes') }}</h2></div>
            <ul v-if="system?.nodes.length" class="nodes"><li v-for="node in system.nodes" :key="node">{{ node }}</li></ul>
            <p v-else class="panel-copy">{{ t('No node data.') }}</p>
          </section>
          <section class="panel content-panel wide">
            <div class="panel-heading"><h2><ClipboardList :size="18" />{{ t('System logs') }}</h2></div>
            <ul v-if="system?.logs.length" class="logs">
              <li v-for="(entry, index) in system.logs" :key="index">
                <span class="log-level">{{ t(entry.level) }}</span><time>{{ new Date(entry.time * 1000).toLocaleTimeString(language === 'zh' ? 'zh-CN' : 'en') }}</time>
                <div><strong>{{ entry.node }}</strong><p>{{ entry.message }}</p></div>
              </li>
            </ul>
            <p v-else class="panel-copy">{{ t(system ? 'No recent ROS warnings or errors.' : 'No log data.') }}</p>
          </section>
        </div>
      </template>
    </main>
  </div>
</template>
