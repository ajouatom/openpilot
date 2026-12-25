import assert from 'node:assert/strict';
import { once } from 'node:events';
import { mkdirSync, writeFileSync } from 'node:fs';
import { createServer } from 'node:net';
import { join } from 'node:path';

const list = 'terminal/commands';
const run = list + '/run';

async function legacy(base, request, expected = 200, origin = base) {
  const response = await fetch(base + '/api/terminal_commands' + (request ? '/run' : ''), {
    method: request ? 'POST' : 'GET', headers: { Origin: origin, 'Content-Type': 'application/json' },
    body: JSON.stringify(request), signal: AbortSignal.timeout(5000),
  });
  assert.equal(response.status, expected);
  return response.json();
}

export async function verifyCommands(root, host) {
  mkdirSync(join(root, 'terminal'), { recursive: true });
  const features = ['terminal_commands', 'run_terminal_command'];
  await host('read', async (api, base) => {
    const available = (await api('capabilities')).supported_features;
    for (const name of features) assert.ok(!available.includes(name));
    await api(list, 'GET', undefined, 503);
    await api(run, 'POST', { command: 'help' }, 503);
    await legacy(base, undefined, 503);
    await legacy(base, { command: 'help' }, 503);
  });
  await host('full', async api => {
    assert.deepEqual((await api(list)).commands.map(c => c.name), ['help', 'web-intro']);
    await api(run, 'POST', { command: 'vision_on' }, 503);
  });

  const camera = createServer(socket => socket.end());
  try {
    camera.listen(0, '127.0.0.1');
    await once(camera, 'listening');
    writeFileSync(join(root, 'camera-port'), String(camera.address().port));
    await host('full', async (api, base) => {
      const available = (await api('capabilities')).supported_features;
      for (const name of features) assert.ok(available.includes(name));
      const catalog = await api(list);
      assert.deepEqual(await legacy(base), catalog);
      assert.equal(catalog.ok, true);
      assert.equal(catalog.command, 'carrot');
      assert.deepEqual(catalog.commands.map(c => c.name), ['help', 'vision', 'web-intro']);
      for (const { name, summary, usage } of catalog.commands) {
        assert.ok(summary && usage.startsWith('carrot ' + name));
      }
      const command = (command, ...args) => api(run, 'POST', { command, args });
      assert.equal((await command('help')).out, catalog.commands.map(c => c.usage).join('\n'));
      assert.deepEqual(await legacy(base, { command: ' WEB-INTRO ' }),
        { ok: true, rc: 0, out: '/intro?preview=1', error: '' });
      await legacy(base, { command: 'vision_on' }, 403, 'http://other.invalid');
      await api(run, 'POST', { command: 'web-lab' }, 404);
      const unknown = await legacy(base, { command: 'sh', args: ['-c', 'echo'] }, 404);
      assert.equal(unknown.ok, false);
      assert.ok(unknown.rc && unknown.error);
      for (const body of [
        { command: 'help', args: 'vision' }, { command: 'vision_on', cwd: '/' },
        { command: 'web-intro', args: ['--save'] }, { command: 'vision_on', args: ['--port', '1'] },
        { command: 'vision', args: ['start', ';'] }, { command: 'vision', args: ['log', '--lines', '0'] },
      ]) await api(run, 'POST', body, 400);
      await legacy(base, { command: 'vision_on', args: ['x'.repeat(4096)] }, 413);
      assert.equal((await api('drive/diagnostics')).phase, 'idle');

      const starts = await Promise.all([command('vision', 'start'), legacy(base, { command: 'vision_on' })]);
      for (const result of starts) assert.equal(JSON.parse(result.out).phase, 'running');
      assert.equal((await api('drive/diagnostics')).phase, 'running');
      const stopped = JSON.parse((await command('vision_off')).out);
      assert.equal(stopped.phase, 'stopped');
      assert.deepEqual(JSON.parse((await command('vision', 'logs', '--lines', '1')).out), stopped.events.at(-1));
      assert.equal(JSON.parse((await command('vision', 'status')).out).phase, 'stopped');
      assert.equal((await api('terminal/status')).alive, false);
    });
  } finally {
    camera.close();
  }
}
