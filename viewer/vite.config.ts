import { defineConfig } from 'vite';

// GitHub Pages serves the repository at /<repo>/. VIEWER_BASE overrides it (e.g. "/" or "./").
export default defineConfig(({ command }) => ({
  base: process.env.VIEWER_BASE ?? (command === 'build' ? '/arm-motion-control/' : '/'),
  build: {
    target: 'es2022',
    outDir: 'dist',
    assetsInlineLimit: 0,
    chunkSizeWarningLimit: 800,
  },
  server: { port: 5173, strictPort: true },
  preview: { port: 4173, strictPort: true },
}));
