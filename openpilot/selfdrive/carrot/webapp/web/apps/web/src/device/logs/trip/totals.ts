import type { DashcamSegment } from '@carrot/protocol';
import { createEventClock, type Timeline } from '../replay/timeline.ts';
import { accelerationKind, maxPerKind, mergeGapMs, type AccelerationKind } from '../replay/event-policy.ts';
import type { TripEvent, TripSignal, TripTotals } from './types.ts';

const mergeGapNs = BigInt(mergeGapMs) * 1_000_000n;
type Car = Extract<TripSignal, { type: 'car' }>;
type Excursion = { startNs: bigint; lastNs: bigint; peak: number; event: TripEvent };
type Edges = {
  enabled: boolean;
  active: boolean;
  stop: boolean;
  override: boolean;
  corner: boolean;
  fcw: boolean;
  ldw: boolean;
  distracted: boolean;
  accel?: Excursion;
  decel?: Excursion;
};

export interface TripState extends TripTotals {
  lastIndex: number;
  steerRatio: number;
  wheelbase: number;
  edges: Edges;
}

function resetEdges(): Edges {
  return {
    enabled: false, active: false, stop: false, override: false, corner: false,
    fcw: false, ldw: false, distracted: false,
  };
}

function lateralAcceleration(car: Car, speed: number, state: TripState) {
  if (speed < 5.5) return 0;
  const yaw = car.yawRate ?? 0;
  if (Number.isFinite(yaw) && Math.abs(yaw) > 1e-3) return Math.abs(speed * yaw);
  const angle = car.steeringDeg ?? 0;
  if (!Number.isFinite(angle)) return 0;
  return Math.abs(speed * speed * Math.tan(angle / state.steerRatio * Math.PI / 180) / state.wheelbase);
}

/** Carry edge state across consecutive segments, never a car integration interval. */
export class TripAccumulator {
  private readonly state: TripState;
  private readonly item: DashcamSegment;
  private readonly pending = new Map<TripEvent, bigint>();
  private lastCarNs = 0n;
  private lastControlNs = 0n;
  private lastWarningsNs = 0n;

  constructor(item: DashcamSegment, previous?: TripState) {
    this.item = item;
    this.state = previous ?? {
      durationSec: 0, distanceKm: 0, maxSpeedKph: 0, autoSec: 0, autoKm: 0, activeSec: 0,
      gasSec: 0, brakeSec: 0, overrides: 0, overrideSec: 0, disengagements: 0, stops: 0,
      stopSec: 0, corners: 0, maxLatAccel: 0, warnings: { fcw: 0, ldw: 0, distracted: 0 }, samples: 0,
      counts: { hardAccel: 0, overAccel: 0, hardBrake: 0, overDecel: 0 }, events: [],
      lastIndex: item.index, steerRatio: 14, wheelbase: 2.8, edges: resetEdges(),
    };
    if (previous && previous.lastIndex + 1 !== item.index) this.state.edges = resetEdges();
    this.state.lastIndex = item.index;
  }

  push(signal: TripSignal): void {
    const { time } = signal;
    if (time <= 0n) return;
    const state = this.state;
    const { edges } = state;
    switch (signal.type) {
      case 'params':
        if (signal.steerRatio && Number.isFinite(signal.steerRatio) && signal.steerRatio > 0) state.steerRatio = signal.steerRatio;
        if (signal.wheelbase && Number.isFinite(signal.wheelbase) && signal.wheelbase > 0) state.wheelbase = signal.wheelbase;
        break;
      case 'control':
        if (time <= this.lastControlNs) return;
        this.lastControlNs = time;
        if (edges.enabled && !signal.enabled) state.disengagements++;
        edges.enabled = signal.enabled;
        edges.active = signal.active;
        if (!signal.enabled) edges.override = false;
        break;
      case 'warnings':
        if (time <= this.lastWarningsNs) return;
        this.lastWarningsNs = time;
        for (const key of ['fcw', 'ldw', 'distracted'] as const) {
          if (signal[key] && !edges[key]) state.warnings[key]++;
          edges[key] = signal[key];
        }
        break;
      case 'car':
        if (time <= this.lastCarNs || !Number.isFinite(signal.speed)) return;
        this.car(signal, this.lastCarNs ? Math.min(0.5, Number(time - this.lastCarNs) / 1e9) : 0);
        this.lastCarNs = time;
    }
  }

  private car(car: Car, dt: number) {
    const state = this.state;
    const { edges } = state;
    const speed = Math.max(0, car.speed);
    const driving = car.drivingGear || speed > 0.3;
    state.samples++;
    state.maxSpeedKph = Math.max(state.maxSpeedKph, speed * 3.6);
    if (edges.enabled || driving) state.durationSec += dt;
    if (driving) state.distanceKm += speed * dt / 1000;
    if (edges.enabled) {
      state.autoSec += dt;
      if (driving) state.autoKm += speed * dt / 1000;
      if (edges.active) state.activeSec += dt;
    } else if (driving) {
      if (car.gasPressed) state.gasSec += dt;
      if (car.brakePressed) state.brakeSec += dt;
    }

    const override = edges.enabled && car.steeringPressed;
    if (override && !edges.override) state.overrides++;
    if (override) state.overrideSec += dt;
    edges.override = override;
    if (car.standstill && !edges.stop) state.stops++;
    if (car.standstill) state.stopSec += dt;
    edges.stop = car.standstill;
    const lateral = lateralAcceleration(car, speed, state);
    state.maxLatAccel = Math.max(state.maxLatAccel, lateral);
    if (lateral >= 3 && !edges.corner) state.corners++;
    edges.corner = lateral >= 3;

    const value = car.accel;
    if (value === undefined || !Number.isFinite(value)) {
      edges.accel = edges.decel = undefined;
    } else {
      const kind = accelerationKind(value);
      if (kind) this.excursion(car.time, value, kind);
    }
  }

  private excursion(time: bigint, value: number, kind: AccelerationKind) {
    const { edges, counts, events } = this.state;
    const side = value > 0 ? 'accel' : 'decel';
    let current = edges[side];
    if (!current || time < current.lastNs || time - current.lastNs >= mergeGapNs) {
      const event = { item: this.item, kind, timeMs: 0, peak: Number(value.toFixed(2)) } satisfies TripEvent;
      current = edges[side] = { startNs: time, lastNs: time, peak: value, event };
    } else {
      current.lastNs = time;
      if (Math.abs(value) <= Math.abs(current.peak)) return;
      current.peak = value;
      const { event } = current;
      event.peak = Number(value.toFixed(2));
      if (event.kind === kind) return;
      // Upgrade the original crossing, even if the weaker category was capped.
      counts[event.kind]--;
      const index = events.indexOf(event);
      if (index >= 0) events.splice(index, 1);
      this.pending.delete(event);
      event.kind = kind;
    }
    if (++counts[kind] <= maxPerKind) {
      events.push(current.event);
      if (current.event.item.index === this.item.index) this.pending.set(current.event, current.startNs);
    }
  }

  finish(timeline: Timeline): TripState | undefined {
    if (!this.lastCarNs) return undefined;
    const clock = createEventClock(timeline);
    const { edges, events } = this.state;
    // An unlisted open event may still become a listed hard event next segment.
    for (const current of [edges.accel, edges.decel]) {
      if (current?.event.item.index === this.item.index) this.pending.set(current.event, current.startNs);
    }
    for (const [event, time] of this.pending) event.timeMs = clock(time);
    events.sort((a, b) => a.item.index - b.item.index || a.timeMs - b.timeMs);
    return this.state;
  }
}
