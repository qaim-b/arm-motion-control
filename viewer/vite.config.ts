import { defineConfig } from 'vite';

// GitHub Pages serves the repository at /<repo>/. The build and `vite preview` (whose command is
// also 'serve') use that path, so preview serves exactly what Pages will; the dev server uses /.
// VIEWER_BASE overrides it (e.g. "/" or "./").
export default defineConfig(({ command, isPreview }) => ({
  base: process.env.VIEWER_BASE ?? (command === 'build' || isPreview ? '/arm-motion-control/' : '/'),
  build: {
    target: 'es2022',
    outDir: 'dist',
    assetsInlineLimit: 0,
    chunkSizeWarningLimit: 800,
  },
  server: { port: 5173, strictPort: true },
  preview: { port: 4173, strictPort: true },
}));
