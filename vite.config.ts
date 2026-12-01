import { defineConfig } from 'vitest/config';

export default defineConfig({
  // Relative asset URLs, so one build works at any path (GitHub Pages serves it from /<repo>/).
  base: './',
  // The MuJoCo module looks for its .wasm next to itself; pre-bundling would separate the two.
  optimizeDeps: { exclude: ['@mujoco/mujoco'] },
  build: { sourcemap: true, chunkSizeWarningLimit: 1500 },
  server: { port: 5173, strictPort: true },
  preview: { port: 4173, strictPort: true },
  test: { include: ['tests/**/*.test.ts'], testTimeout: 60_000 },
});
