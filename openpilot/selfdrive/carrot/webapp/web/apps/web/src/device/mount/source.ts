import { createEffect, createSignal, onSettled } from 'solid-js';
import type { StreamState } from '@carrot/protocol';
import type { DeviceStream } from '../stream';
import { createMountSensor, createSample, emptyMount, type MountInput, type MountSample, type MountState } from './sensor';

const degrees = (radians: number) => radians * 180 / Math.PI;

// A PC has no sensor to wait for, so its page shows the control that moves a sample.
// A comma device never does, not even while its own readings are missing.
const isPc = (stream: StreamState | null | undefined) => {
  const device = stream?.states.deviceState?.payload;
  return !!device && 'deviceType' in device && device.deviceType === 'pc' && !stream?.states.accelerometer?.payload;
};

function inputOf(stream: StreamState | null | undefined): MountInput {
  const states = stream?.states;
  const device = states?.deviceState?.payload, camera = states?.roadCameraState?.payload, car = states?.carState?.payload;
  const calibration = states?.liveCalibration?.payload, sample = states?.accelerometer, lean = sample?.payload;
  const learned = calibration && 'rpyCalib' in calibration && (calibration.calibrated || calibration.outOfRange)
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

export function createMountSource(stream: DeviceStream): MountSource {
  const sensor = createMountSensor();
  let latest = emptyMount();
  const [state, setState] = createSignal<MountState>(latest);
  const [sample, setSample] = createSignal<MountSample>();
  let hand: MountSample | undefined;
  function update(now: StreamState | null | undefined) {
    if (isPc(now)) {
      if (hand) return;
      setSample(hand = createSample());
    } else if (hand) setSample(hand = undefined);
    setState(latest = hand ? hand.read() : sensor.next(inputOf(now)));
  }
  let seen: StreamState | null | undefined;
  createEffect(stream, now => { update(seen = now); });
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
