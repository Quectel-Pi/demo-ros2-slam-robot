// Build assets for the operator route and proxy development API and WebSocket traffic.
import { defineConfig } from 'vite'
import vue from '@vitejs/plugin-vue'

export default defineConfig({
  plugins: [vue()],
  base: '/operator-assets/',
  build: { outDir: '../web/operator-dist', emptyOutDir: true },
  server: { proxy: { '/api': { target: 'http://127.0.0.1:8766', ws: true } } },
})
