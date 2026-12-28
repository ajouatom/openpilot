import { createHash } from 'node:crypto';
import type { Plugin } from 'vite';

// The Android probe reads the first 64 KiB of the device page without running JS.
// Describe its initial scripts and styles after Vite has rewritten preload URLs.
export function deviceAssetManifest(): Plugin {
  return {
    name: 'carrot-device-asset-manifest',
    apply: 'build',
    generateBundle: {
      order: 'post',
      handler(_, bundle) {
        const page = bundle['index.html'];
        if (!page || page.type !== 'asset') this.error('Missing device index.html');
        const html = Buffer.from(page.source).toString('utf8');
        const paths = new Set(Array.from(html.matchAll(/(?:src|href)="\/(assets\/[\w.-]+\.(?:js|css))"/g), match => match[1]));
        const counts = { entry: 0, styles: 0 };
        const assets = Array.from(paths, path => {
          const file = bundle[path];
          if (!file) this.error('Missing device entry asset: ' + path);
          const type = path.endsWith('.js') ? 'entry' : 'styles';
          const count = ++counts[type];
          const id = 'app.' + type + (count === 1 ? '' : '.' + count);
          const hash = createHash('sha256').update(file.type === 'chunk' ? file.code : file.source).digest('hex');
          return { id, kind: 'bundle', source: 'src/device/main.tsx', path, hash };
        });
        if (!counts.entry || !html.includes('</head>')) this.error('Missing device entry point');
        const json = JSON.stringify({ schemaVersion: 1, assets }).replaceAll('<', '\\u003c');
        const tag = '<script id="carrotAssetManifest" type="application/json">' + json + '</script>';
        page.source = html.replace('</head>', () => '  ' + tag + '\n  </head>');
        if (Buffer.byteLength(page.source) > 64 * 1024) this.error('Device index exceeds Android discovery limit');
      },
    },
  };
}
