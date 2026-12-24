import { defineConfig } from 'vite';
import solid from '@solidjs/vite-plugin';
import { bundleGuard } from '../../scripts/bundle-guard.mjs';

export default defineConfig({
  base: './',
  plugins: [solid(), bundleGuard('demo')],
  resolve: { dedupe: ['solid-js', '@solidjs/web'] },
  build: { target: 'es2022' },
});
