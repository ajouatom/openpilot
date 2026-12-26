import { fileURLToPath } from 'node:url';
import { defineConfig } from 'vite';
import solidPlugin from '@solidjs/vite-plugin';
import { bundleGuard } from '../../scripts/bundle-guard.mjs';

const here = (path: string) => fileURLToPath(new URL(path, import.meta.url));

export default defineConfig(({ mode }) => {
  if (mode !== 'device' && mode !== 'demo') throw new Error('Choose --mode demo or --mode device');
  const device = mode === 'device';
  return {
    root: device ? here('./src/device/') : here('./'),
    base: device ? '/' : './',
    publicDir: device ? false : here('./public/'),
    plugins: [solidPlugin(), bundleGuard(mode)],
    resolve: {
      dedupe: ['solid-js', '@solidjs/web'],
      alias: { '@': here('./src') },
    },
    build: {
      target: 'es2022',
      outDir: here(device ? './dist-device/' : './dist/'),
      emptyOutDir: true,
    },
  };
});
