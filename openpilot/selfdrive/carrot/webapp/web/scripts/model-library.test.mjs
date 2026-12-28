import assert from 'node:assert/strict';
import test from 'node:test';
import { labels } from '../apps/web/src/device/models/labels.ts';
import { hostLine, installed, lastDrive, picked, resendable } from '../apps/web/src/device/models/library.ts';

const t = labels.ko;
const sha = 'a'.repeat(64);
const data = (library, jetlink) => ({ jetlink, library: {
  effective: 'n16',
  models: [
    { id: 'n16', name: 'N16 Nav', noo: true, host_only: false, jetson_sha256: sha },
    { id: 'springbock', name: 'Springbock', noo: false, host_only: true, jetson_sha256: 'b'.repeat(64) },
    { id: 'springbock-noo-v8', name: 'Springbock NOO v8 (Jetson)', noo: true, host_only: true, jetson_sha256: 'c'.repeat(64) },
  ],
  ...library,
} });
const internal = last => data({ internal_model: { last, models: [
  { id: 'cd210', name: 'CD210', available: true }, { id: 'popv2', name: 'POPv2', available: false },
] } });

test('the last drive tells what ran and what comes next', () => {
  assert.equal(lastDrive(internal(null), 'cd210', t), undefined);
  assert.equal(lastDrive(internal({ selected: 'cd210', running: 'cd210', error: null }), 'cd210', t), '지난 주행 모델: CD210');
  assert.equal(lastDrive(internal({ selected: 'cd210', running: 'cd210', error: null }), 'popv2', t),
    '지난 주행 모델: CD210 · POPv2 다음 시동부터 적용');
  assert.equal(lastDrive(internal({ selected: 'popv2', running: 'cd210', error: 'missing' }), 'popv2', t),
    '지난 주행 모델: CD210 · POPv2 불러오기 실패, CD210으로 주행함 (missing)');
});

test('only a bundle that is known to be absent is marked', () => {
  assert.ok(installed(undefined, 'popv2') && installed(internal(null), 'cd210'));
  assert.ok(!installed(internal(null), 'popv2'));
});

test('a choice that did not reach the Jetlink host can be sent again', () => {
  const pick = (model, failed = false) => data({ app_pick: { model, failed } });
  assert.equal(picked(pick('n16', true), t), 'Jetlink 호스트에 보낸 선택: N16 Nav · 다운로드 또는 준비 실패 · 다시 선택하면 재시도');
  assert.equal(picked(data(), t), undefined);
  assert.ok(resendable(pick('n16', true), 'n16') && resendable(pick('n16'), 'springbock'));
  // An app runs standard Springbock in place of NOO v8.
  assert.ok(!resendable(pick('springbock'), 'springbock-noo-v8') && !resendable(pick('n16'), 'n16'));
  assert.ok(!resendable(data(), 'n16') && !resendable(undefined, 'n16'));
});

test('the host names its model and its progress', () => {
  assert.equal(hostLine(data({}, null), t), undefined);
  assert.equal(hostLine(data({}, { sha256: 'x' }), t), undefined);
  assert.equal(hostLine(data({}, { sha256: sha }), t), 'Jetlink 호스트 실행 중: N16 Nav · NOO 지원');
  assert.equal(hostLine(data({}, { sha256: sha, preparation: { stage: 'download', fraction: 0.42 } }), t),
    'Jetlink 호스트 준비 중: N16 Nav · NOO 지원 · download · 42%');
  assert.match(hostLine(data({}, { sha256: 'c'.repeat(64) }), t), /Parallax V4\.2\.14/);
  assert.equal(hostLine(data({}, { sha256: 'd'.repeat(64) }), t), 'Jetlink 호스트 실행 중: ' + 'd'.repeat(12));
});
