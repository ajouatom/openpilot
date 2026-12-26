import assert from 'node:assert/strict';
import { copyFileSync, existsSync, mkdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

export async function verifyDriveTools(root, host) {
  const controls = ['request_recording', 'read_sound_config', 'read_sound_asset'];
  const record = 'drive/recording';
  const key = join(root, 'params/d/ScreenRecord');
  await host('read', async api => {
    const features = (await api('capabilities')).supported_features;
    for (const name of controls) assert.ok(!features.includes(name), name);
    await api(record, 'PATCH', { enabled: true }, 503);
    await api('drive/sound', 'GET', undefined, 503);
    assert.ok(!existsSync(key));
  });

  const pack = join(root, 'assets/sounds');
  const expected = new URL('../../../assets/sounds/engage.wav', import.meta.url);
  mkdirSync(pack, { recursive: true });
  copyFileSync(expected, join(pack, 'engage.wav'));
  writeFileSync(join(root, 'params/d/LanguageSetting'), 'main_ko');
  await host('full', async (api, url) => {
    const features = (await api('capabilities')).supported_features;
    for (const name of controls) assert.ok(features.includes(name), name);
    for (const bad of [{}, { enabled: 1 }, { enabled: true, key: 'Other' }])
      await api(record, 'PATCH', bad, 400);
    assert.ok(!existsSync(key));
    // No recorder runs in the fixture, so this receipt must never claim a recording started.
    const change = enabled => api(record, 'PATCH', { enabled });
    assert.deepEqual(await change(true), { requested: true });
    assert.equal(readFileSync(key, 'utf8'), '1');
    const inode = statSync(key).ino;
    await change(true);
    assert.equal(statSync(key).ino, inode);
    assert.deepEqual(await change(false), { requested: false });
    assert.equal(readFileSync(key, 'utf8'), '0');

    const { clips } = await api('drive/sound');
    const clip = clips.find(c => c.alert === 1);
    assert.equal(clip.asset, 'sounds.engage.wav');
    const response = await fetch(url + '/api/v1/drive/sound/' + clip.asset, { signal: AbortSignal.timeout(5000) });
    assert.equal(response.status, 200);
    assert.equal(response.headers.get('content-type'), 'audio/wav');
    assert.deepEqual(Buffer.from(await response.arrayBuffer()), readFileSync(expected));
    await api('drive/sound/sounds.unknown.wav', 'GET', undefined, 404);
    writeFileSync(join(root, 'params/d/SoundLanguageSetting'), 'zh-Hans');
    assert.equal((await api('drive/sound')).clips.find(c => c.alert === 1).asset, 'sounds_chs.engage.wav');
  });
}
