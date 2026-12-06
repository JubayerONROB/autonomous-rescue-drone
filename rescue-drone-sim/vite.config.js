import { defineConfig } from 'vite';

// base './' so the production build works from any folder or static host
export default defineConfig({
  base: './',
  build: { chunkSizeWarningLimit: 900 },
});
