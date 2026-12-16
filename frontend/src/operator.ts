// Connect Vue state to the robot HTTP endpoints and the live control socket.
import { onMounted, onUnmounted, ref, shallowRef } from 'vue'

export type Point = { x: number; y: number }
export type Pose = Point & { yaw: number }
export type Grid = { width: number; height: number; resolution: number; origin: Pose; data: number[] }
export type Direction = 'forward' | 'backward' | 'left' | 'right' | 'turn_left' | 'turn_right'
type Corridor = { phase: string; route_revision: number | null; route: [number, number][] | null; fault: string | null }
type Target = { status: string; target: Point | null; reason?: string | null; distance_remaining_m?: number | null;
  corridor?: Corridor; saved_map?: Record<string, string> | null }
type NavigationFailure = { reason: string; evidence: string | null; bag?: string;
  recording: 'unavailable' | 'pending' | 'saved' | 'partial' | 'error' }
type Capabilities = { operator?: boolean; navigation?: boolean; exploration?: boolean; manual?: boolean;
  camera?: boolean; camera_on_demand?: boolean; maps?: boolean; known_map?: boolean; corridor?: boolean; precheck_only?: boolean;
  resume_mapping?: boolean; forward_test_goal_m?: number;
  navigation_window?: { min_forward_m: number; max_distance_m: number; max_lateral_m: number } }
type Status = { mode: string; manual_available: boolean; autonomy_ready: boolean; lidar_ready: boolean;
  navigation_server_ready?: boolean;
  localized: boolean; motor_available: boolean; hardware: boolean; needs_initial_pose: boolean;
  map_match?: 'checking' | 'insufficient' | 'mismatch' | 'matched' | null;
  waiting_for_pose?: boolean; waiting_for_lidar?: boolean; fault?: string | null; uptime_s: number }
type Guard = { available?: boolean; state?: string; points?: number; nearest_m?: number | null; detour_enabled?: boolean;
  hold_reason?: string | null;
  hold_s?: number; hold_timeout_s?: number; detour_attempts?: number; detour_blocked?: boolean; nav_active?: boolean }
type State = { client_id: string; source: string; pose: Pose | null; navigation: Target; exploration?: Target;
  navigation_failure?: NavigationFailure | null;
  battery?: { voltage_v: number | null; status: string }; battery_percent?: number | null;
  operator: Status; guard?: Guard; camera?: { available: boolean; generation: string | null };
  mapping_resume?: { status: 'ready' | 'matching' | 'verify' | 'failed'; name: string | null; reason?: string };
  map_revision: number; path: [number, number][]; scan?: { points: Point[] }; error?: string | null
  capabilities?: Capabilities }
type Simulation = { source: 'simulation'; client_id: string; mode: string; manual_available: boolean;
  pose: Point & { theta: number }; target: Point | null; path: Point[]; map: number[];
  explore_state: string; uptime_seconds: number; estop: boolean }
export type SystemState = { nodes: string[]; uptime_s: number;
  logs: { time: number; level: string; node: string; message: string }[] }

// Send an HTTP request and surface the server's error message.
export async function request<T>(path: string, body?: unknown): Promise<T> {
  const response = await fetch(path, body === undefined ? { cache: 'no-store' } : {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
  })
  if (!response.ok) {
    const error = await response.json().catch(() => ({}))
    throw new Error(typeof error.detail === 'string' ? error.detail : 'Request failed (' + response.status + ')')
  }
  return response.json() as Promise<T>
}

// Share reactive robot state, connectivity and operator actions across the page.
export function useOperator() {
  const grid = shallowRef<Grid | null>(null)
  const state = shallowRef<State | null>(null)
  const caps = ref<Capabilities>({})
  const online = ref(false)
  const simulation = ref(false)
  const message = ref('')
  let socket: WebSocket | null = null
  let heartbeat = 0
  let retry = 0
  let lastRevision = -1
  let mapPending = false
  let disposed = false
  let viewingCamera = false

  // Keep the session alive and tell the server whether this client needs video.
  function sendHeartbeat(connection: WebSocket | null) {
    if (connection?.readyState === WebSocket.OPEN) {
      connection.send(viewingCamera && caps.value.camera_on_demand ? 'camera:heartbeat' : 'heartbeat')
    }
  }

  // Report a change in camera demand without waiting for the next heartbeat.
  function watchCamera(viewing: boolean) {
    viewingCamera = viewing
    sendHeartbeat(socket)
  }

  // Fetch a changed grid without overlapping map downloads.
  async function updateMap(connection: WebSocket) {
    // State updates carry a revision so a large map only needs one successful fetch per version.
    if (mapPending || !state.value || lastRevision === state.value.map_revision) return
    mapPending = true
    const revision = state.value.map_revision
    try {
      const result = await request<{ map: Grid | null }>('/api/robot/state')
      if (socket === connection) {
        grid.value = result.map
        lastRevision = revision
      }
    } finally {
      mapPending = false
    }
  }

  // Read capabilities and open a state socket for this page instance.
  async function connect() {
    caps.value = await request<Capabilities>('/api/robot/capabilities').catch(() => ({}))
    if (disposed) return
    const connection = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/api/ws')
    socket = connection
    connection.onopen = () => {
      sendHeartbeat(connection)
      heartbeat = window.setInterval(() => { sendHeartbeat(connection) }, 500)
    }
    // Normalize simulator and live messages so both views use the same reactive state.
    connection.onmessage = (event: MessageEvent<string>) => {
      const snapshot = JSON.parse(event.data) as State | Simulation
      if (snapshot.source === 'simulation') {
        const sim = snapshot as Simulation
        simulation.value = true
        caps.value = { navigation: true, exploration: true, manual: true }
        const scale = 0.1
        // Convert simulation grid units into the display's map coordinates.
        const mapPoint = (p: Point) => ({ x: p.x * scale, y: p.y * scale })
        if (!grid.value || sim.map.some((value, index) => value !== grid.value?.data[index])) {
          grid.value = { width: 46, height: 34, resolution: scale, origin: { x: 0, y: 0, yaw: 0 }, data: sim.map }
        }
        state.value = {
          source: sim.source, client_id: sim.client_id, pose: { ...mapPoint(sim.pose), yaw: sim.pose.theta },
          navigation: { status: sim.mode === 'navigate' ? 'executing' : 'idle',
            target: sim.target ? mapPoint(sim.target) : null },
          exploration: { status: sim.explore_state.toLowerCase(), target: null },
          path: sim.path.map((p) => [p.x * scale, p.y * scale]), map_revision: 0,
          operator: { mode: sim.estop ? 'emergency_stop' : sim.mode, manual_available: sim.manual_available,
            autonomy_ready: !sim.estop && !['manual', 'navigate', 'explore'].includes(sim.mode),
            lidar_ready: false, localized: true, motor_available: false, hardware: false,
            needs_initial_pose: false, uptime_s: sim.uptime_seconds },
        }
      } else if ('operator' in snapshot) {
        if (snapshot.capabilities) caps.value = snapshot.capabilities
        state.value = snapshot
        if (snapshot.error) message.value = snapshot.error
        void updateMap(connection).catch(() => { message.value = 'Could not read the live map' })
      } else {
        message.value = 'Start the rover in operator mode to use this interface.'
        return
      }
      online.value = true
    }
    // Clear control state for the lost session before attempting a new connection.
    connection.onclose = () => {
      online.value = false
      state.value = null
      grid.value = null
      lastRevision = -1
      window.clearInterval(heartbeat)
      if (!disposed) retry = window.setTimeout(() => { void connect() }, 1200)
    }
  }

  onMounted(() => { void connect() })
  onUnmounted(() => {
    disposed = true
    window.clearInterval(heartbeat)
    window.clearTimeout(retry)
    socket?.close()
  })

  // Attach the active client identity when submitting an operator action.
  async function action(path: string, payload: Record<string, unknown> = {}) {
    if (!online.value || !state.value?.client_id) throw new Error('Connect to the rover first')
    message.value = ''
    try {
      return await request<Record<string, unknown>>(path, { client_id: state.value.client_id, ...payload })
    } catch (error) {
      message.value = (error as Error).message
      throw error
    }
  }

  // Send a direction or stop using the transport selected for this runtime.
  function drive(control: Direction | 'stop') {
    if (simulation.value) {
      const name = control === 'turn_left' ? 'rotate-left' : control === 'turn_right' ? 'rotate-right' : control
      void action('/api/command', { action: control === 'stop' ? 'stop' : 'manual', control: name }).catch(() => {})
    } else if (socket?.readyState === WebSocket.OPEN) {
      socket.send(JSON.stringify({ type: 'drive', control }))
    }
  }

  return { grid, state, caps, online, simulation, message, request, action, drive, watchCamera }
}
