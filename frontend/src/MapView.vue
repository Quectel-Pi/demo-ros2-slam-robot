<script setup lang="ts">
// Render an occupancy grid and convert touch gestures into map positions.
import { Maximize, Minimize, Minus, Plus, RotateCcw, ScanLine } from 'lucide-vue-next'
import { computed, onMounted, onUnmounted, ref, watch } from 'vue'
import { t } from './language'
import type { Grid, Point, Pose } from './operator'

const props = defineProps<{ grid: Grid | null; pose: Pose | null; target: Point | null; path: [number, number][];
  scan: Point[]; picking: boolean; title: string; active: boolean; showScan?: boolean; previewPose?: Pose | null }>()
const emit = defineEmits<{ pick: [point: Point]; invalid: [] }>()
const surface = ref<HTMLCanvasElement | null>(null)
const container = ref<HTMLElement | null>(null)
const expanded = ref(false)
const scanVisible = ref(false)
const pointers = new Map<number, Point>()
let raster: HTMLCanvasElement | null = null
let observer: ResizeObserver | null = null
let width = 1
let height = 1
let zoom = 1
let offset = { x: 0, y: 0 }
let gesture = false
let start: Point = { x: 0, y: 0 }
let frame = 0

const mapScale = computed(() => props.grid ? props.grid.resolution : null)
// Calculate a scale that fits the whole grid inside the canvas.
const fit = () => props.grid ? Math.min((width - 24) / props.grid.width, (height - 24) / props.grid.height) : 1
// Combine fit, user zoom and pan into a single view transform.
const view = () => {
  const scale = Math.max(0.001, fit()) * zoom
  return { scale, x: (width - (props.grid?.width ?? 0) * scale) / 2 + offset.x,
    y: (height - (props.grid?.height ?? 0) * scale) / 2 + offset.y }
}

// Cache the occupancy cells as pixels so overlays can redraw independently.
function updateRaster() {
  const grid = props.grid
  if (!grid || grid.data.length !== grid.width * grid.height) {
    raster = null
    schedule()
    return
  }
  raster = document.createElement('canvas')
  raster.width = grid.width
  raster.height = grid.height
  const ctx = raster.getContext('2d')!
  const pixels = ctx.createImageData(grid.width, grid.height)
  for (let row = 0; row < grid.height; row++) {
    for (let column = 0; column < grid.width; column++) {
      const value = grid.data[row * grid.width + column]
      if (value < 0) continue
      const index = ((grid.height - 1 - row) * grid.width + column) * 4
      const color = value >= 65 ? [104, 130, 168] : value > 19 ? [169, 189, 216] : [232, 242, 252]
      pixels.data.set([...color, 255], index)
    }
  }
  ctx.putImageData(pixels, 0, 0)
  schedule()
}

// Draw the map and overlay the route, scan and vehicle markers.
function draw() {
  const canvas = surface.value
  if (!canvas) return
  const ratio = Math.min(window.devicePixelRatio || 1, 2)
  if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
    canvas.width = Math.round(width * ratio)
    canvas.height = Math.round(height * ratio)
  }
  const ctx = canvas.getContext('2d')!
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0)
  ctx.clearRect(0, 0, width, height)
  const grid = props.grid
  if (!grid || !raster) return
  const v = view()
  ctx.imageSmoothingEnabled = false
  ctx.drawImage(raster, v.x, v.y, grid.width * v.scale, grid.height * v.scale)
  const cosine = Math.cos(grid.origin.yaw)
  const sine = Math.sin(grid.origin.yaw)
  // Convert a map point in metres into canvas pixels.
  function project(point: Point): Point {
    const dx = point.x - grid!.origin.x
    const dy = point.y - grid!.origin.y
    return { x: v.x + (cosine * dx + sine * dy) * v.scale / grid!.resolution,
      y: v.y + (grid!.height - (-sine * dx + cosine * dy) / grid!.resolution) * v.scale }
  }

  const pose = props.pose
  if (pose && (scanVisible.value || props.showScan)) {
    ctx.fillStyle = '#0ba6be'
    const c = Math.cos(pose.yaw)
    const s = Math.sin(pose.yaw)
    for (const point of props.scan) {
      const p = project({ x: pose.x + c * point.x - s * point.y, y: pose.y + s * point.x + c * point.y })
      ctx.fillRect(p.x - 1, p.y - 1, 2, 2)
    }
  }
  if (props.path.length) {
    ctx.beginPath()
    props.path.forEach(([x, y], index) => {
      const p = project({ x, y })
      if (index === 0) ctx.moveTo(p.x, p.y)
      else ctx.lineTo(p.x, p.y)
    })
    ctx.lineJoin = 'round'
    ctx.lineCap = 'round'
    ctx.strokeStyle = '#edf7ff'
    ctx.lineWidth = 5
    ctx.stroke()
    ctx.strokeStyle = '#2183ff'
    ctx.lineWidth = 2.5
    ctx.stroke()
  }
  if (props.target) {
    const p = project(props.target)
    ctx.beginPath()
    ctx.moveTo(p.x, p.y + 5)
    ctx.quadraticCurveTo(p.x - 8, p.y - 4, p.x - 8, p.y - 8)
    ctx.arc(p.x, p.y - 8, 8, Math.PI, 0)
    ctx.quadraticCurveTo(p.x + 8, p.y - 4, p.x, p.y + 5)
    ctx.fillStyle = '#12a775'
    ctx.fill()
    ctx.beginPath()
    ctx.arc(p.x, p.y - 8, 2.8, 0, Math.PI * 2)
    ctx.fillStyle = '#ffffff'
    ctx.fill()
  }
  // Draw a position marker with heading relative to the map origin.
  function drawPose(marker: Pose, color: string, halo: string) {
    const p = project(marker)
    ctx.save()
    ctx.translate(p.x, p.y)
    ctx.beginPath()
    ctx.arc(0, 0, 13, 0, Math.PI * 2)
    ctx.fillStyle = halo
    ctx.fill()
    ctx.beginPath()
    ctx.arc(0, 0, 8.5, 0, Math.PI * 2)
    ctx.fillStyle = color
    ctx.fill()
    ctx.rotate(-(marker.yaw - grid!.origin.yaw))
    ctx.beginPath()
    ctx.moveTo(5.5, 0)
    ctx.lineTo(-3.5, -4)
    ctx.lineTo(-2, 0)
    ctx.lineTo(-3.5, 4)
    ctx.closePath()
    ctx.fillStyle = '#ffffff'
    ctx.fill()
    ctx.restore()
  }
  if (pose) drawPose(pose, '#166bf3', '#3487ff45')
  if (props.previewPose) drawPose(props.previewPose, '#7046cb', '#7046cb45')
}

// Combine repeated redraw requests into one animation frame.
function schedule() {
  if (frame) return
  frame = requestAnimationFrame(() => { frame = 0; draw() })
}

// Restore the centred view at its default zoom.
function reset() { zoom = 1; offset = { x: 0, y: 0 }; schedule() }
// Zoom around a pointer or moving pinch centre.
function magnify(factor: number, point = { x: width / 2, y: height / 2 }, moved = point) {
  const before = view()
  const relative = { x: (point.x - before.x) / before.scale, y: (point.y - before.y) / before.scale }
  zoom = Math.max(0.6, Math.min(14, zoom * factor))
  const after = view()
  offset.x += moved.x - after.x - relative.x * after.scale
  offset.y += moved.y - after.y - relative.y * after.scale
  schedule()
}

// Translate a pointer event into coordinates relative to the canvas.
function position(event: PointerEvent | WheelEvent): Point {
  const box = surface.value!.getBoundingClientRect()
  return { x: event.clientX - box.left, y: event.clientY - box.top }
}

// Register a pointer at the start of a gesture.
function down(event: PointerEvent) {
  if (!props.grid || event.button !== 0) return
  const point = position(event)
  if (!pointers.size) { start = point; gesture = false }
  pointers.set(event.pointerId, point)
  if (pointers.size > 1) gesture = true
  surface.value?.setPointerCapture(event.pointerId)
}

// Use one pointer to pan or two to change scale.
function move(event: PointerEvent) {
  const previous = pointers.get(event.pointerId)
  if (!previous) return
  const point = position(event)
  const other = [...pointers].find(([id]) => id !== event.pointerId)?.[1]
  if (other) {
    const before = Math.hypot(previous.x - other.x, previous.y - other.y)
    const after = Math.hypot(point.x - other.x, point.y - other.y)
    // Find the midpoint of the two active pointers.
    const middle = (p: Point) => ({ x: (p.x + other.x) / 2, y: (p.y + other.y) / 2 })
    if (before > 2) magnify(after / before, middle(previous), middle(point))
  } else if (gesture || Math.hypot(point.x - start.x, point.y - start.y) > 5) {
    gesture = true
    offset.x += point.x - previous.x
    offset.y += point.y - previous.y
    schedule()
  }
  pointers.set(event.pointerId, point)
}

// Separate a tap from a gesture and emit a valid free-cell centre.
function up(event: PointerEvent) {
  if (!pointers.delete(event.pointerId) || gesture || !props.picking || !props.grid) return
  const v = view()
  const p = position(event)
  const grid = props.grid
  const x = Math.floor((p.x - v.x) / v.scale)
  // Canvas rows increase downward. Flip the row before converting the cell centre to metres.
  const y = Math.floor(grid.height - (p.y - v.y) / v.scale)
  if (x < 0 || x >= grid.width || y < 0 || y >= grid.height || grid.data[y * grid.width + x] !== 0) {
    emit('invalid')
    return
  }
  const dx = (x + 0.5) * grid.resolution
  const dy = (y + 0.5) * grid.resolution
  const c = Math.cos(grid.origin.yaw)
  const s = Math.sin(grid.origin.yaw)
  emit('pick', { x: grid.origin.x + c * dx - s * dy, y: grid.origin.y + s * dx + c * dy })
}

// Leave the expanded map view on Escape.
function escape(event: KeyboardEvent) { if (event.key === 'Escape') expanded.value = false }
onMounted(() => {
  observer = new ResizeObserver(([entry]) => { width = entry.contentRect.width; height = entry.contentRect.height; schedule() })
  observer.observe(container.value!)
  window.addEventListener('keydown', escape)
  updateRaster()
})
onUnmounted(() => {
  observer?.disconnect()
  window.removeEventListener('keydown', escape)
  cancelAnimationFrame(frame)
})
watch(() => props.grid, (grid, previous) => {
  if (grid?.width !== previous?.width || grid?.height !== previous?.height) reset()
  updateRaster()
})
watch(() => [props.pose, props.previewPose, props.target, props.scan, props.path, props.showScan, scanVisible.value], schedule)
</script>

<template>
  <section class="map-card" :class="{ expanded }" :aria-label="t('Occupancy map')">
    <div ref="container" class="map-surface">
      <canvas ref="surface" role="img" :aria-label="t('SLAM occupancy map')"
        :class="{ picking }" @pointerdown="down" @pointermove="move" @pointerup="up"
        @pointercancel="pointers.delete($event.pointerId)" @lostpointercapture="pointers.delete($event.pointerId)"
        @wheel.prevent="magnify($event.deltaY < 0 ? 1.15 : 1 / 1.15, position($event))" />
      <div class="map-title"><span class="status-dot" :class="{ on: active && grid }"></span>{{ title }}</div>
      <div v-if="!grid" class="map-empty">{{ t('Waiting for the map') }}</div>
      <button class="map-full icon-button" type="button" :aria-label="t(expanded ? 'Close full screen map' : 'Full screen map')"
        @click="expanded = !expanded"><Minimize v-if="expanded" :size="18" /><Maximize v-else :size="18" /></button>
      <div class="map-tools" :aria-label="t('Map controls')">
        <button type="button" :aria-label="t('Zoom in')" :disabled="!grid" @click="magnify(1.35)"><Plus :size="18" /></button>
        <button type="button" :aria-label="t('Zoom out')" :disabled="!grid" @click="magnify(1 / 1.35)"><Minus :size="18" /></button>
        <button type="button" :aria-label="t('Reset map view')" :disabled="!grid" @click="reset"><RotateCcw :size="16" /></button>
        <button type="button" :aria-label="t('Show laser points')" :aria-pressed="showScan || scanVisible" :disabled="showScan || !scan.length"
          @click="scanVisible = !scanVisible"><ScanLine :size="18" /></button>
      </div>
      <div v-if="grid" class="map-legend">
        <span><i class="robot"></i> {{ t('Rover') }}</span><span><i class="free"></i> {{ t('Free') }}</span>
        <span><i class="wall"></i> {{ t('Occupied') }}</span><span><i class="goal"></i> {{ t('Target') }}</span>
      </div>
      <div v-if="mapScale" class="map-scale">{{ t('{size} cm / cell', { size: (mapScale * 100).toFixed(0) }) }}</div>
    </div>
  </section>
</template>
