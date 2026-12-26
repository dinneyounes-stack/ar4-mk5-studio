import fs from 'node:fs';
import path from 'node:path';
import { defineConfig, type Plugin } from 'vite';
import react from '@vitejs/plugin-react';

/**
 * Strips raw uncompressed `.stl` source meshes (`dist/models/`) from production builds
 * so only the compressed `.glb` bundles (`dist/models-glb/`) are deployed (~1.02 MB total).
 */
function stripRawStlsFromDist(): Plugin {
  let outDir = 'dist';
  return {
    name: 'strip-raw-stls-from-dist',
    apply: 'build',
    configResolved(config) {
      outDir = config.build.outDir;
    },
    closeBundle() {
      const rawStlDistDir = path.resolve(process.cwd(), outDir, 'models');
      if (fs.existsSync(rawStlDistDir)) {
        fs.rmSync(rawStlDistDir, { recursive: true, force: true });
      }
    },
  };
}

export default defineConfig({
  base: process.env.VITE_BASE_PATH || './',
  plugins: [react(), stripRawStlsFromDist()],
  worker: {
    format: 'es',
  },
  optimizeDeps: {
    include: ['three', '@react-three/fiber', '@react-three/drei', 'zustand', 'lucide-react'],
  },
  build: {
    target: 'es2022',
    sourcemap: false,
  },
});
