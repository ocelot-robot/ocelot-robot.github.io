import { defineConfig } from 'vite';

// User/org Pages site (ocelot-robot.github.io) is served from the domain root.
export default defineConfig({
  base: '/',
  server: { host: '127.0.0.1' },
  preview: { host: '127.0.0.1' },
  build: { target: 'es2022' },
});
