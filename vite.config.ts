import { defineConfig } from 'vite';

// User/org Pages site (ocelot-robot.github.io) is served from the domain root.
export default defineConfig({
  base: '/',
  server: { host: '127.0.0.1' },
  preview: { host: '127.0.0.1' },
  build: { target: 'es2022', chunkSizeWarningLimit: 1500 },
  // mujoco.js references itself as a (pthread) worker; ES format allows its top-level await.
  worker: { format: 'es' },
  // mujoco.js locates mujoco.wasm via new URL(..., import.meta.url); pre-bundling would break that.
  optimizeDeps: { exclude: ['mujoco'] },
});
