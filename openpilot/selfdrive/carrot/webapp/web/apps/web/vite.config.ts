import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { defineConfig } from 'vite';
import solidPlugin from '@solidjs/vite-plugin';
import { terminalStyles } from './src/device/terminal/styles-plugin';
import { bundleGuard } from '../../scripts/bundle-guard.mjs';

const here = (path: string) => fileURLToPath(new URL(path, import.meta.url));

export default defineConfig(({ mode }) => {
  if (mode !== 'device' && mode !== 'demo') throw new Error('Choose --mode demo or --mode device');
  const device = mode === 'device';
  return {
    root: device ? here('./src/device/') : here('./'),
    base: device ? '/' : './',
    publicDir: device ? false : here('./public/'),
    plugins: [
      device && terminalStyles(),
      solidPlugin(),
      !device && {
        name: 'carrot-prepaint',
        transformIndexHtml(html) {
          const script = readFileSync(here('./prepaint.js'), 'utf8');
          return html.replace('<!-- prepaint -->', () => '<script>' + script + '</script>');
        },
      },
      bundleGuard(mode),
    ],
    worker: {
      plugins: () => [{
        name: 'seek-bzip-metadata',
        enforce: 'pre',
        load(id) {
          // The decoder imports its package manifest for these two fields.
          // Exclude unrelated repository links and contributor contact details.
          if (!id.endsWith('/seek-bzip/package.json')) return;
          const { version, license } = JSON.parse(readFileSync(id, 'utf8'));
          return JSON.stringify({ version, license });
        },
      }],
    },
    server: device ? {} : {
      fs: { allow: [here('../../'), here('../../../../../assets/')] },
    },
    resolve: {
      dedupe: ['solid-js', '@solidjs/web'],
      alias: {
        '@': here('./src'),
        '@artwork': here('../../../../../assets'),
      },
    },
    build: {
      target: 'es2022',
      outDir: here(device ? './dist-device/' : './dist/'),
      emptyOutDir: true,
      rolldownOptions: device ? {} : {
        output: {
          codeSplitting: {
            groups: [{ name: 'settings-catalog', test: /settings-catalog[\\/]generated[\\/]/ }],
          },
        },
      },
    },
  };
});
