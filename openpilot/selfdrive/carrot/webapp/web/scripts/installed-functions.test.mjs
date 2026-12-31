import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { kstFields, kstToday, rangeQuery, spanLabel, spanOf } from '../apps/web/src/device/logs/download/by-time.ts';
import { drivePercent, driveJobId, forgetDriveJob, startDrive } from '../apps/web/src/device/logs/upload/drive-job.ts';
import { limitsMonitoring, settingValue, valueGuide } from '../apps/web/src/device/settings/queries.ts';
import { describeGpsSpeed } from '../apps/web/src/device/stock/gps-speed.ts';
import { storageParts, storageSize } from '../apps/web/src/device/system/storage-parts.ts';

test('a time range is Korean time whatever the zone of the phone', () => {
  assert.deepEqual(kstFields(1766847599.7), { date: '2025-12-27', time: '23:59:59' });
  const now = Date.parse('2026-12-27T20:30:00Z');
  assert.deepEqual(kstToday(now), { start: Date.parse('2026-12-27T15:00:00Z') / 1000, end: Date.parse('2026-12-28T15:00:00Z') / 1000 });
  assert.equal(spanLabel({ startEpoch: 0, endEpoch: 60 }), '1970-01-01 09:00:00 – 1970-01-01 09:01:00');
  assert.equal(rangeQuery('2026-12-28T10:00:00', '2026-12-28T10:05', ['front', 'rlog']),
    'start=2026-12-28T10%3A00%3A00&end=2026-12-28T10%3A05&kind=road&kind=rlog');
  for (const until of ['2026-12-28T10:00:00', '2026-12-28T09:59:59', 'T']) {
    assert.equal(rangeQuery('2026-12-28T10:00:00', until, ['wide']), undefined, until);
  }
});

test('ticked segments of several drives become one time range', () => {
  const at = (start, end) => ({ start, end });
  assert.deepEqual(spanOf([at(500, 560), at(100, 160), at(0, 0)]), at(100, 560));
  assert.equal(spanOf([at(0, 0)]), undefined); // the clock was not set yet
});

test('used space that nothing explains is other, and a broken reading shows nothing', () => {
  const sizes = { software: 10, carrot: 0, logs: 20, video: 30, screen: 5 };
  const bytes = reading => storageParts(reading)?.map(part => part.bytes);
  assert.deepEqual(bytes({ free: 20, total: 100, sizes }), [10, 0, 20, 30, 5, 15]);
  // Sizes are up to a minute older than the free space.
  assert.deepEqual(bytes({ free: 60, total: 100, sizes }), [10, 0, 20, 10, 0, 0]);
  for (const broken of [{ free: 2, total: 1, sizes }, { free: 0, total: 0, sizes }, { free: 1, total: 9, sizes: { ...sizes, video: undefined } }, { ok: true }]) {
    assert.equal(storageParts(broken), undefined);
  }
  assert.deepEqual([storageSize(2 ** 30, 'GiB'), storageSize(5e9, 'GB'), storageSize(1, 'GB'), storageSize(0, 'GB')], ['1.0 GiB', '5.0 GB', '<0.1 GB', '0.0 GB']);
});

test('the learned GPS speed is explained as in the installed web', () => {
  const learned = describeGpsSpeed({ enabled: true, ratio: 0.978, samples: 12345, min_samples: 300, p10: 0.975, p90: 0.98 }, 'ko');
  assert.deepEqual(learned.lines, ['상태: 학습됨 · 샘플 12,345개', '바퀴 속도 오차: +2.2% (실제 = 바퀴 × 0.9780)',
    '학습 분포 p10~p90: 0.9750 ~ 0.9800', '표시·카메라 적용: 켜짐 (Joongyu Lab › 크루즈·속도 › GPS 실제 속도 보정)']);
  const learning = describeGpsSpeed({ enabled: false, ratio: 0, samples: 12, min_samples: 300, p10: null, p90: null }, 'en');
  assert.equal(learning.lines[0], 'State: learning · 12 / 300 samples');
  assert.equal(learning.lines.length, 2);
});

const file = JSON.parse(readFileSync(new URL('../../../../carrot_settings.json', import.meta.url), 'utf8'));
const items = Object.fromEntries(file.params.map(({ descr, edescr, cdescr, title, etitle, ctitle, ...item }) => [item.name, {
  ...item, title: { ko: title, en: etitle, zh: ctitle }, description: { ko: descr, en: edescr, zh: cdescr },
}]));

test('every setting explains its values in the picker, in three languages', () => {
  const snapshot = { items, values: {}, is_metric: true };
  const value = (name, number, locale = 'ko') => settingValue(snapshot, name, locale, number);
  assert.equal(value('HapticFeedbackWhenSpeedCamera', 1), '1 · 핸들 진동');
  assert.equal(value('ShowPlotMode', 8, 'en'), '8 · Curvature');
  assert.equal(value('LaneChangeBsd', -1), '-1 · BSD 사용 안 함');
  assert.equal(value('CancelButtonMode', 1), '1 · 가감속·조향 제어 해제');
  // The text goes on after the list.
  assert.equal(value('HyundaiCameraSCC', 3), '3 · 순정 크루즈(CAN-FD 종제어 배선)');
  assert.deepEqual([0, 1, 2].map(number => value('ShowNavMap', number)), ['끄기', '미니맵', '위성지도']);
  assert.equal(value('LanelessCentering', 100), '100%');
  const pickers = Object.values(items).filter(item => !item.options && item.max - item.min > 1 && valueGuide(item, 'ko'));
  assert.equal(pickers.length, 36);
  for (const item of pickers) for (const locale of ['en', 'zh-Hans']) assert.ok(valueGuide(item, locale), item.name + ' ' + locale);
  // A sentence that only mentions some numbers is not a list of choices.
  assert.equal(valueGuide(items.LanelessCentering, 'ko'), undefined);
});

test('every driver monitoring mode that limits it asks first', () => {
  const { min, max } = items.DriverMonitoringMode;
  const modes = Array.from({ length: max - min + 1 }, (_, i) => min + i);
  assert.deepEqual(modes.filter(mode => limitsMonitoring('DriverMonitoringMode', mode)), [1, 2, 3]);
  assert.ok(!limitsMonitoring('CruiseGapLevels', 3));
});

test('a transfer that runs already is followed instead of refused', async t => {
  const store = new Map();
  t.mock.method(globalThis, 'fetch', async () => answer);
  Object.defineProperty(globalThis, 'localStorage', { configurable: true, value: {
    getItem: key => store.get(key) ?? null, setItem: (key, value) => store.set(key, value), removeItem: key => store.delete(key),
  } });
  t.after(() => { delete globalThis.localStorage; });
  let answer = Response.json({ ok: false, error: 'upload already running', job_id: 'other' }, { status: 409 });
  assert.equal(await startDrive(['r--0'], false), 'other');
  assert.equal(driveJobId(), 'other');
  answer = Response.json({ ok: false, error: 'Google Drive is not configured' }, { status: 409 });
  await assert.rejects(startDrive(['r--0'], false), /not configured/);
  forgetDriveJob('older');
  assert.equal(driveJobId(), 'other');
  forgetDriveJob('other');
  assert.equal(driveJobId(), undefined);
  assert.deepEqual([[0, 0, 'running'], [50, 200, 'running'], [200, 200, 'running'], [0, 0, 'done']]
    .map(([bytes_current, bytes_total, status]) => drivePercent({ bytes_current, bytes_total, status })), [0, 25, 99, 100]);
});
