import { createEffect, createSignal, onSettled } from 'solid-js';
import { apiJson, supportsFeature, type Capabilities, type paths, type StreamState } from '@carrot/protocol';
import type { DeviceStream } from '../stream';
import { createMountSensor, createSample, emptyMount, type Learned, type MountInput, type MountSample, type MountState } from './sensor';

const settings = '/api/v1/device/settings' satisfies keyof paths;
const savedMs = 15_000;
const degrees = (radians: number) => radians * 180 / Math.PI;

// A PC has no sensor to wait for, so its page shows the control that moves a sample.
// A comma device never does, not even while its own readings are missing.
const isPc = (stream: StreamState | null | undefined) => {
  const device = stream?.states.deviceState?.payload;
  return !!device && 'deviceType' in device && device.deviceType === 'pc' && !stream?.states.accelerometer?.payload;
};

/** The calibration that the device keeps, as its own screen shows it. */
async function readSaved(signal: AbortSignal): Promise<Learned | null> {
  const { status, pitch, yaw } = (await apiJson('get', settings, { signal, timeoutMs: 6000 })).calibration ?? {};
  // The other two states still learn, so their angles are not final.
  if (status !== 'calibrated' && status !== 'invalid') return null;
  return Number.isFinite(pitch) && Number.isFinite(yaw) ? { pitch: pitch!, yaw: yaw! } : null;
}

const calibrationOf = (stream: StreamState | null | undefined) => {
  const calibration = stream?.states.liveCalibration?.payload;
  return calibration && 'rpyCalib' in calibration ? calibration : undefined;
};

function inputOf(stream: StreamState | null | undefined, saved: Learned | null): MountInput {
  const states = stream?.states;
  const device = states?.deviceState?.payload, camera = states?.roadCameraState?.payload, car = states?.carState?.payload;
  const calibration = calibrationOf(stream), sample = states?.accelerometer, lean = sample?.payload;
  // The live value needs the driving model, which is not running yet right after the ignition.
  const learned = !calibration ? saved : calibration.calibrated || calibration.outOfRange
    ? { pitch: degrees(calibration.rpyCalib[1]), yaw: degrees(calibration.rpyCalib[2]) } : null;
  return {
    nowMs: performance.now(),
    started: device && 'started' in device ? device.started : null,
    device: device && 'deviceType' in device ? device.deviceType : null,
    camera: camera && 'sensor' in camera ? camera.sensor ?? null : null,
    speedMps: car && 'vEgo' in car ? car.vEgo ?? null : null,
    lean: sample && lean && 'acceleration' in lean
      ? { timeMs: Number(BigInt(sample.source_monotonic_time) / 1000n) / 1000, force: lean.acceleration, shake: lean.shake } : null,
    learned,
  };
}

export interface MountSource {
  state: () => MountState;
  /** The newest state, also before the signal has spread. */
  latest: () => MountState;
  sample: () => MountSample | undefined;
  move: MountSample['move'];
}

export function createMountSource(stream: DeviceStream, features: () => Capabilities): MountSource {
  const sensor = createMountSensor();
  let latest = emptyMount();
  const [state, setState] = createSignal<MountState>(latest);
  const [sample, setSample] = createSignal<MountSample>();
  let hand: MountSample | undefined;
  let saved: Learned | null = null;
  function update(now: StreamState | null | undefined) {
    if (isPc(now)) {
      if (hand) return;
      setSample(hand = createSample());
    } else if (hand) setSample(hand = undefined);
    setState(latest = hand ? hand.read() : sensor.next(inputOf(now, saved)));
  }
  let seen: StreamState | null | undefined;
  createEffect(stream, now => { update(seen = now); });
  createEffect(() => supportsFeature(features(), 'get_stock_settings'), supported => {
    if (!supported) return;
    const ending = new AbortController();
    const read = () => {
      if (hand || document.hidden || calibrationOf(seen)) return;
      // A failed read keeps the last one. The next turn tries again.
      readSaved(ending.signal).then(value => { saved = value; }, () => {});
    };
    read();
    const timer = setInterval(read, savedMs);
    return () => {
      ending.abort();
      clearInterval(timer);
    };
  });
  onSettled(() => {
    // A silent stream sends no update that could end the wait.
    const timer = setInterval(() => { if (!hand && latest.note === 'wait') update(seen); }, 1000);
    return () => clearInterval(timer);
  });
  return {
    state, sample, latest: () => latest,
    move(delta) {
      if (!hand) return;
      hand.move(delta);
      setState(latest = hand.read());
    },
  };
}
