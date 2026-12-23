import assert from 'node:assert/strict';
import { existsSync, mkdirSync, readFileSync, readdirSync, renameSync, statSync, symlinkSync, unlinkSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';
import { createSettingBridge } from '../../../../../tools/carrot_assistant/setting_bridge.mjs';
import { createToolsBridge, toolActions } from '../../../../../tools/carrot_assistant/tools_bridge.mjs';
import { createDriveBridge } from '../../../../../tools/carrot_assistant/drive_bridge.mjs';

const read = path => readFileSync(path, 'utf8');

function relay(api, publish, role, token, bridge, owner) {
  function queue(operation, fields = {}) {
    bridge.queue(owner, operation, fields);
    return bridge.poll(owner);
  }
  function execute(command, status) {
    if (role === 'tools') publish(true);
    return api('assistant/' + role, 'POST', { action: 'execute', token, command }, status);
  }
  function ack(command, reply) {
    assert.equal(reply.status, 'result');
    const receipt = bridge.ack(owner, command.id, reply.result);
    assert.equal(receipt.status, 'completed');
    return receipt.result;
  }
  async function run(operation, fields, blocked) {
    const command = queue(operation, fields);
    const reply = await execute(command);
    if (blocked) {
      assert.deepEqual(reply, { status: 'blocked', reason: blocked });
      bridge.remove(owner);
      return;
    }
    return { ...reply, result: ack(command, reply) };
  }
  return { queue, execute, ack, run };
}

async function settings(root, api, token, publish) {
  const bridge = createSettingBridge();
  const { queue, execute, ack, run } = relay(api, publish, 'settings', token, bridge, 'writer');
  publish(true);
  const other = await api('assistant/settings', 'POST', { action: 'enable', confirmed: true });
  assert.equal(other.status, 'granted');
  const second = relay(api, publish, 'settings', other.token, bridge, 'second');
  publish(false);
  // History is scoped to the selected vehicle, just like the manual editor.
  writeFileSync(join(root, 'params/d/CarName'), 'HYUNDAI_SONATA');
  const name = 'SoundVolumeAdjust';
  const param = join(root, 'params/d', name);
  writeFileSync(param, '80');
  const change = { name, mode: 'delta', value: 5 };
  const prepare = async () => (await run('prepare', change)).result;
  assert.equal((await run('read', { name })).result.current, 80);
  const proposal = await prepare();
  assert.equal(proposal.status, 'prepared');
  assert.equal(proposal.commit_required, true);
  assert.equal(proposal.current, 80);
  assert.equal(proposal.proposed, 85);
  const fields = { proposal_id: proposal.proposal_id };
  await second.run('commit', fields, 'no_proposal');
  assert.equal(read(param), '80');

  // Two deliveries of the same pending command must produce one relative change.
  const commit = queue('commit', fields);
  const [first, retry] = await Promise.all([execute(commit), execute(commit)]);
  assert.deepEqual(retry, first);
  const applied = ack(commit, first);
  assert.equal(applied.status, 'applied');
  assert.equal(applied.current, 85);
  assert.equal(read(param), '85');
  assert.equal((await run('read', { name })).result.current, 85);
  const changes = (await api('settings/audit')).history.filter(change =>
    change.name === name && change.source === 'voice_assistant');
  assert.deepEqual(changes.map(({ prev, next }) => [prev, next]), [[80, 85]]);
  const { id, expires_at } = commit;
  await execute({ id, expires_at, operation: 'read', name }, 409);

  const cancelled = await prepare();
  assert.equal((await run('cancel')).result.status, 'cancelled');
  await run('commit', { proposal_id: cancelled.proposal_id }, 'no_proposal');
  assert.equal(read(param), '85');
  const stale = await prepare();
  const { versions } = await api('settings/snapshot');
  await api('settings/value', 'PATCH', { name, value: 95, expected_version: versions[name] });
  await run('commit', { proposal_id: stale.proposal_id }, 'state_changed');
  assert.deepEqual(await execute(commit), first);
  assert.equal(read(param), '95');

  const { result } = await second.run('prepare', change);
  const revoked = second.queue('commit', { proposal_id: result.proposal_id });
  await api('assistant/settings', 'POST', { action: 'disable', token: other.token });
  await second.execute(revoked, 403);
  assert.equal(read(param), '95');
}

async function tools(root, api, grants, publish) {
  const { run, queue, execute, ack } = relay(api, publish, 'tools', grants.tools, createToolsBridge(), 'operator');
  const prepare = async action => {
    const { result } = await run('prepare', { action });
    assert.equal(result.status, 'prepared');
    return { proposal_id: result.proposal_id };
  };
  async function job(fields, expected) {
    const command = queue('commit', fields);
    const reply = await execute(command);
    assert.deepEqual(await execute(command), reply);
    const result = ack(command, reply);
    assert.equal(result.status, 'running');
    const deadline = Date.now() + 5000;
    while (true) {
      // Each poll is a new relay command. Replaying the commit returns its original receipt.
      const reply = await run('status', { job_id: result.job_id });
      if (reply.result.status !== 'running' || Date.now() >= deadline) {
        assert.equal(reply.result.status, expected);
        return reply.progress;
      }
      await delay(25);
    }
  }

  await unsupported(root, api, grants.drive, run);
  const recording = join(root, 'params/d/ScreenRecord');
  writeFileSync(recording, '0');
  for (const [action, before, after] of [['record_start', '0', '1'], ['record_stop', '1', '0']]) {
    const request = await prepare(action);
    assert.equal(read(recording), before);
    assert.equal((await run('commit', request)).result.status, 'requested');
    assert.equal(read(recording), after);
  }
  const backup = join(root, 'media/params_backup.json');
  const save = await prepare('backup_settings');
  assert.ok(!existsSync(backup));
  await job(save, 'completed');
  assert.deepEqual(JSON.parse(read(backup)), await api('system/backup'));

  const video = join(root, 'videos/clip.ts');
  const link = join(root, 'videos/excluded.ts');
  writeFileSync(video, 'original');
  symlinkSync(backup, link);
  const stale = await prepare('delete_all_videos');
  writeFileSync(join(root, 'incoming'), 'replaced');
  renameSync(join(root, 'incoming'), video);
  await job(stale, 'failed');
  assert.equal(read(video), 'replaced');
  const progress = await job(await prepare('delete_all_videos'), 'completed');
  assert.deepEqual(progress, { count: 1, applied: 1, skipped: 1 });
  assert.ok(!existsSync(video));
  assert.equal(read(link), read(backup));

  writeFileSync(join(root, 'params/d/IsEngaged'), '0');
  const reboot = join(root, 'params/d/DoReboot');
  const camera = join(root, 'params/d/CalibrationParams');
  const cached = join(root, 'params/d_tmp/CalibrationParams');
  const torque = join(root, 'params/d/LiveTorqueParameters');
  mkdirSync(join(root, 'params/d_tmp'));
  writeFileSync(camera, 'current');
  writeFileSync(cached, 'pending');
  writeFileSync(torque, 'learned');
  const reset = queue('commit', await prepare('reset_calib'));
  assert.deepEqual([read(camera), read(cached)], ['current', 'pending']);
  assert.ok(!existsSync(reboot));
  const reply = await execute(reset);
  assert.deepEqual(ack(reset, reply), { status: 'requested', action: 'reset_calib' });
  assert.deepEqual(reply.progress, { count: 3, applied: 3, skipped: 0 });
  assert.ok(!existsSync(camera) && !existsSync(cached));
  assert.equal(read(torque), 'learned');
  assert.ok(!existsSync(join(root, 'params/d/OnroadCycleRequested')));
  assert.equal(read(reboot), '1');

  // Replaying the commit must not clear a new calibration or request another reboot.
  unlinkSync(reboot);
  writeFileSync(camera, 'new');
  assert.deepEqual(await execute(reset), reply);
  assert.equal(read(camera), 'new');
  const request = await prepare('reboot');
  assert.ok(!existsSync(reboot));
  assert.equal((await run('commit', request)).result.status, 'requested');
  assert.equal(read(reboot), '1');
}

async function unsupported(root, api, token, run) {
  writeFileSync(join(root, 'diagnostics/tmux.txt'), 'fixture');
  const files = () => readdirSync(root, { recursive: true }).sort()
    .filter(path => path !== 'assistant-runtime/status.json')
    .map(path => [path, statSync(join(root, path), { bigint: true }).mtimeNs]);
  const before = files();
  for (const action of toolActions.filter(name => name.startsWith('git_'))) {
    await run('prepare', { action }, 'unsupported');
  }
  for (const action of ['send_tmux_log', 'server_tmux_log']) {
    await run('prepare', { action }, 'local_review');
  }
  const drive = createDriveBridge();
  drive.queue('driver', { action: 'gap_set', value: 3 });
  const command = drive.poll('driver');
  const reply = await api('assistant/drive', 'POST', { action: 'execute', token, command });
  assert.deepEqual(reply, { status: 'blocked', reason: 'control_unavailable' });
  assert.deepEqual(files(), before);
}

export async function verifyAssistantExecution(root, api, grants, publish) {
  await settings(root, api, grants.settings, publish);
  await tools(root, api, grants, publish);
}
