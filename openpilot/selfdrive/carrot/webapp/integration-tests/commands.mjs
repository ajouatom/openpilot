import assert from 'node:assert/strict';
import { mkdirSync } from 'node:fs';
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
  await host('full', async (api, base) => {
    const available = (await api('capabilities')).supported_features;
    for (const name of features) assert.ok(available.includes(name));
    const catalog = await api(list);
    assert.deepEqual(await legacy(base), catalog);
    assert.equal(catalog.ok, true);
    assert.equal(catalog.command, 'carrot');
    assert.deepEqual(catalog.commands.map(c => c.name), ['help', 'web-intro']);
    for (const { name, summary, usage } of catalog.commands) {
      assert.ok(summary && usage.startsWith('carrot ' + name));
    }
    assert.equal((await api(run, 'POST', { command: 'help' })).out, catalog.commands.map(c => c.usage).join('\n'));
    assert.deepEqual(await legacy(base, { command: ' WEB-INTRO ' }),
      { ok: true, rc: 0, out: '/intro?preview=1', error: '' });
    await legacy(base, { command: 'help' }, 403, 'http://other.invalid');
    for (const command of ['web-lab', 'vision']) await api(run, 'POST', { command }, 404);
    const unknown = await legacy(base, { command: 'sh', args: ['-c', 'echo'] }, 404);
    assert.equal(unknown.ok, false);
    assert.ok(unknown.rc && unknown.error);
    for (const body of [{ command: 'help', args: 'web-intro' }, { command: 'help', cwd: '/' },
      { command: 'web-intro', args: ['--save'] }]) await api(run, 'POST', body, 400);
    await legacy(base, { command: 'help', args: ['x'.repeat(4096)] }, 413);
    assert.equal((await api('terminal/status')).alive, false);
  });
}
