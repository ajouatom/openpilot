import assert from 'node:assert/strict';
import { readdirSync, readFileSync } from 'node:fs';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

const apps = fileURLToPath(new URL('../apps/', import.meta.url));
export const deviceApps = ['web', 'intro'];

// Namespace identifiers and router sentinels do not denote network targets.
const localIdentifiers = new Set([
  'http://www.w3.org/2000/svg', 'http://www.w3.org/1998/Math/MathML',
  'http://www.w3.org/1999/xlink', 'http://www.w3.org/XML/1998/namespace',
  'http://sr', 'https://action/',
]);

// The device assistant uses the phone's internet connection. No guest or demo endpoint.
const assistantTargets = new Set([
  'https://carrot-mcp.shind0.synology.me/bridge/',
  'https://carrot-mcp.shind0.synology.me/account/mcp',
  'https://chatgpt.com/plugins',
  'https://chatgpt.com/settings/plugins-settings',
  'https://play.google.com/store/apps/details?id=com.openai.chatgpt',
]);

export function inspectText(mode, name, text) {
  // Never print the value that triggered a failure.
  const forbidden = /-----BEGIN [A-Z ]*PRIVATE KEY-----|(?:gh[pousr]_|github_pat_)[\w-]{20,}|Bearer\s+[a-z0-9._~-]{12,}|(?:password|secret|api[_-]?key|access[_-]?token)["']?\s*[:=]\s*["'][^"']{8,}["']|\b(?:10|127|192\.168|172\.(?:1[6-9]|2\d|3[01]))\.(?:\d{1,3}\.){1,2}\d{1,3}\b/i;
  assert.ok(!forbidden.test(text), 'Possible credential or local address in ' + name);
  if (name.endsWith('.txt')) return; // license references
  for (const [url] of text.matchAll(/(?:https?|wss?):\/\/[^\s"'\x60<>]+/gi)) {
    assert.ok(localIdentifiers.has(url) || (mode === 'device' && name.endsWith('.js') && assistantTargets.has(url)), 'Unexpected network target in ' + name);
  }
  if (mode === 'demo' || mode === 'guest') {
    assert.ok(!/\/api\//i.test(text), 'Device API in ' + name);
  }
  if (mode !== 'demo') {
    assert.ok(!/demo\.invalid|\/fixtures\/|\/training\/|cw-mock-|모의 주행|예시 경로/.test(text), 'Demo content in ' + name);
  }
}

export function inspectOutput(app, mode) {
  const root = join(apps, app, mode === 'device' ? 'dist-device' : 'dist');
  const files = new Map();
  let discovery = false;
  let support = false;
  const includesGuest = app === 'web' && mode === 'device';
  function walk(dir) {
    for (const entry of readdirSync(join(root, dir), { withFileTypes: true })) {
      const name = dir + entry.name;
      if (entry.isDirectory()) {
        walk(name + '/');
        continue;
      }
      assert.ok(entry.isFile(), 'Unexpected file type in ' + name);
      const path = join(root, name);
      const guest = includesGuest && name.startsWith('support/');
      const page = guest ? name === 'support/guest.html' : name === 'index.html' || (includesGuest && name === 'recovery.html');
      if (mode === 'device' && !page) {
        assert.match(guest ? name.slice('support/'.length) : name, /^assets\/[\w.-]+\.(?:js|css|svg|png|woff2|ttf|wasm)$/);
      }
      if (!/\.(?:woff2|ttf|wasm|jpg|png|mp4|webp|ico)$/.test(name)) {
        assert.match(name, /\.(?:js|html|css|svg|json|txt)$/);
        const text = readFileSync(path, 'utf8');
        inspectText(guest ? 'guest' : mode, name, text);
        if (name.endsWith('.js')) {
          if (guest && text.includes('/ws/support_terminal/')) support = true;
          if (!guest && text.includes('/api/v1/capabilities')) discovery = true;
        }
      }
      files.set(name, path);
    }
  }
  walk('');
  assert.ok(files.has('index.html') && [...files.keys()].some(file => file.endsWith('.js')), app);
  if (mode === 'device') assert.ok(discovery, 'Missing server discovery in ' + app);
  if (includesGuest) {
    assert.ok(files.has('support/guest.html') && support, 'Missing support guest');
    assert.ok(files.has('recovery.html'), 'Missing recovery page');
  }
  return files;
}
