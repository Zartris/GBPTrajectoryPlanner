import react from '@vitejs/plugin-react';
import { defineConfig } from 'vite';

const simulatorPort = process.env.SIMULATOR_PORT ?? '3000';
const simulatorOrigin = `http://127.0.0.1:${simulatorPort}`;

export default defineConfig({
  plugins: [react()],
  server: {
    proxy: {
      '/api': simulatorOrigin,
      '/ws': {
        target: simulatorOrigin.replace('http:', 'ws:'),
        ws: true,
      },
    },
  },
  preview: {
    proxy: {
      '/api': simulatorOrigin,
      '/ws': {
        target: simulatorOrigin.replace('http:', 'ws:'),
        ws: true,
      },
    },
  },
});
