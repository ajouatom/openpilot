import assert from 'node:assert/strict';
import test from 'node:test';
import { decodeDid, decodeReply, didLabel, errorLabel, faultCodes, pidLabel, supportedPids } from '../apps/web/src/device/obd/decoder.ts';
import { formatNumber, liveMetrics, tireMetrics } from '../apps/web/src/device/obd/numbers.ts';

const read = (id, hex, locale = 'en') => decodeReply(id, { ok: true, hex, error: '' }, locale);
const ascii = text => Buffer.from(text, 'ascii').toString('hex');

test('Mode 01 bitmap keeps the continuation bit and never emits a three-digit PID', () => {
  assert.deepEqual(supportedPids('0100', 'BE1FA813').slice(0, 3), ['01', '03', '04']);
  assert.deepEqual(supportedPids('0100', '00180001'), ['0C', '0D', '20']);
  assert.deepEqual(supportedPids('0120', '80000003'), ['21', '3F', '40']);
  assert.deepEqual(supportedPids('01e0', '00000003'), ['FF']);
  for (const hex of ['', 'F', 'NO DATA']) assert.deepEqual(supportedPids('0100', hex), []);
});

test('Mode 01 handles full-width values, fractions, signed offsets and raw fallback', () => {
  assert.equal(pidLabel('0C', 'ko'), '엔진 회전수');
  assert.equal(pidLabel('0C', 'zh-Hans'), '发动机转速');
  for (const [pid, payload, expected] of [
    ['0C', '1770', '1,500 rpm'], ['0C', '1771', '1,500.25 rpm'], ['0D', '3C', '60 km/h'],
    ['04', '80', '50.2 %'], ['05', '14', '-20 °C'], ['42', '3039', '12.35 V'],
    ['43', '01FE', '200.0 %'], ['61', '78', '-5 %'], ['63', '0100', '256 N·m'],
    ['A6', 'FFFFFFFF', '429,496,729.5 km'], ['0C', '12', '12'], ['A6', '1234', '1234'], ['FE', 'CAFE', 'CAFE'],
  ]) assert.equal(read('01' + pid, payload), expected, pid);
});

test('1902FF keeps fault subtype, status flags, and a distinct no-code result', () => {
  const faults = read('1902FF', 'FFC101002FD18A0108', 'ko');
  assert.match(faults, /^U0101-00 · 2F · 지금 고장 · 이번 운행 중 고장 · 대기\(미확정\) · 확정 · 삭제 후 고장 발생/);
  assert.match(faults, /U118A-01 · 08 · 확정$/);
  assert.match(read('1902FF', 'FF0123A5804567010089990200'), /P0123-A5 · 80 · Warning light requested\nC0567-01 · 00\nB0999-02/);
  assert.equal(read('1902FF', 'FF00000000'), 'No trouble codes');
  assert.equal(read('1902FF', 'FF', 'zh-Hans'), '无故障码');
  assert.equal(read('1902FF', 'FFC101'), 'FFC101');
});

test('Identification supports quick and full lists, padded ASCII, VIN, BCD dates and sessions', () => {
  for (const id of ['F187', 'F189', 'F18B', 'F190', 'F191']) {
    for (const locale of ['ko', 'en', 'zh-Hans']) assert.notEqual(didLabel(id, locale), id);
  }
  assert.equal(read('22F187', 'FF00' + ascii('ECU-X ') + 'FF'), 'ECU-X');
  assert.equal(read('22F18B', '20241029'), '2024-10-29');
  assert.equal(read('22F199', '241029'), '2024-10-29');
  assert.equal(read('22F190', ascii('ABCDEFGHJKLMN1234')), 'ABCDEFGHJKLMN1234');
  assert.equal(read('22F190', ascii('A'.repeat(17))), 'Invalid 17-character VIN');
  assert.equal(read('22F186', '03'), 'Extended');
  assert.equal(read('22F189', '10FF'), '10FF');
});

test('Watched payloads match obd/tests reference measurements and respect ECU and length', () => {
  const pack = 'EFFBE7EFB70000000000000E1E901D1D1D1D1D1D1D0049CBB2CB0D00008600007ECA00007DA500005FB400005CFA00518D4500030C000000000BB8';
  const bms = decodeDid('0101', pack, 'en', '7E4');
  assert.match(bms, /Pack voltage 782\.4 V · Pack current 1\.4 A · Pack power 1\.10 kW/);
  assert.match(bms, /Max cell voltage \(#178\) 4\.06 V/);
  assert.match(bms, /Energy charged 2,450\.0 kWh/);
  const capacity = '1FFB740F141E0D021B1D1C1D1D1D1D1D469C6C34000050210003D254922500BC000000000000001D1D1D1D';
  const health = decodeDid('0105', capacity, 'en', '7E4');
  assert.match(health, /Displayed SOC 94\.0 % · SOH 97\.8 %/);
  assert.match(health, /Cell with lowest health #84/);
  assert.doesNotMatch(health, /#0/);
  assert.equal(decodeDid('0101', pack, 'ko', '7B3'), pack);
  assert.equal(decodeDid('0101', pack.slice(2), 'ko', '7E4'), pack.slice(2));
  assert.match(decodeDid('010C', 'FFFFFFFF' + 'CB'.repeat(32), 'en', '7E4'), /#192 4\.06 V$/);
  assert.match(decodeDid('0136', 'FFFFFFFF' + '03E803C8'.repeat(16), 'en', '7E4'), /M32 96\.8 %$/);
  assert.match(decodeDid('0100', '7F9407C8FF7C92', 'en', '7B3'), /Cabin temperature 22\.0 °C · Outside temperature 33\.0 °C/);
  const mcu = Buffer.alloc(26);
  mcu.writeUInt16LE(39019, 6);
  mcu.writeInt16LE(-256, 18);
  mcu.writeUInt16LE(3184, 24);
  const motor = decodeDid('E001', mcu.toString('hex'), 'en', '7E3');
  assert.match(motor, /-25\.6 N·m/);
  assert.match(motor, /780\.4 V/);
  assert.match(motor, /31\.8 °C/);
  assert.match(decodeDid('C00B', 'FFFFFFF8CA41010000C941010000C942010000C842', 'en', '7A0'), /Rear right tire 40\.0 psi · 16 °C/);
  assert.match(decodeDid('E011', '00'.repeat(20) + '55', 'en', '7E5'), /85 %/);
});

test('Live display preserves zero and missing values, profile fields and wheel order', () => {
  const values = { engineRpm: 0, packPower: -2.375, indoorTemp: 22 };
  const ice = liveMetrics({ profile: 'ice', values }, 'ko');
  assert.equal(ice.find(m => m.key === 'engineRpm').value, '0');
  assert.equal(ice.find(m => m.key === 'fuelLevel').value, '—');
  assert.ok(!ice.some(m => m.key === 'packPower'));
  assert.equal(liveMetrics({ profile: 'ev', values }, 'en').find(m => m.key === 'packPower').value, '-2.38');
  for (const profile of ['', 'ice', 'ev']) assert.deepEqual(liveMetrics({ profile, values: {} }, 'zh-Hans'), []);
  assert.equal(formatNumber(NaN, 'en'), '—');
  const tires = tireMetrics({ tires: [{ psi: 40, temperature: -5 }] }, 'zh-Hans');
  assert.equal(tires[0].label, '左前轮');
  assert.equal(tires[0].value, '40.0 psi · -5 °C');
});

test('Negative responses and link errors are translated, unknown errors do not echo transport text', () => {
  assert.equal(errorLabel('no_data', 'ko'), '응답 없음');
  assert.equal(errorLabel('disconnected', 'zh-Hans'), '未连接');
  assert.equal(decodeReply('1902FF', { ok: false, error: 'negative_22', hex: '' }, 'en'), 'NRC 22 · Conditions not met');
  assert.equal(errorLabel('negative_ab', 'en'), 'NRC AB · Request rejected');
  assert.equal(errorLabel('unknown', 'ko'), '알 수 없는 응답');
});

test('Clearing is offered only for codes that a whole report contains', () => {
  assert.deepEqual(faultCodes('FFC101002FD18A0108'), ['U0101-00', 'U118A-01']);
  for (const hex of ['FF', 'FF00000000', 'FFC101', '', 'NO DATA']) assert.deepEqual(faultCodes(hex), [], hex);
});
