import type { ReplayEvent, ReplaySegment, ReplayTelemetry, TripSummary } from './types';

export function formatReplayTime(totalSeconds: number): string {
  const safe = Number.isFinite(totalSeconds) ? Math.max(0, Math.floor(totalSeconds)) : 0;
  const minutes = Math.floor(safe / 60);
  const seconds = safe % 60;
  return `${minutes}:${String(seconds).padStart(2, '0')}`;
}

export function clampReplayTime(timeSec: number, durationSec: number): number {
  if (!Number.isFinite(timeSec)) return 0;
  return Math.min(Math.max(0, durationSec), Math.max(0, timeSec));
}

/** The demo traces are evenly spaced, with a sample at each endpoint. */
export function sampleReplaySeries(values: readonly number[], progress: number) {
  if (!values.length) return undefined;
  const cursor = clampReplayTime(progress, 1) * (values.length - 1);
  const index = Math.floor(cursor);
  const left = values[index];
  const right = values[index + 1] ?? left;
  return left + (right - left) * (cursor - index);
}

// Mock pedal and assist intervals share the same clock as HUD and route reports.
// The recorder cycles between cruise, an override and a short manual interval.
function replayControlsAt(segment: ReplaySegment, seconds: number) {
  const offset = seconds - (segment.index % 3) * 4;
  const manual = offset >= 34 && offset < 45;
  const override = offset >= 15 && offset < 18;
  return {
    manual, override,
    active: !manual && !override,
    gas: manual && offset >= 39 && offset < 43,
    brake: manual && offset < 36,
  };
}

export function replayForwardAt(segment: ReplaySegment, seconds: number) {
  const { forward } = segment;
  const phase = clampReplayTime(seconds, segment.durationSec) / 4;
  // Relative speed is the derivative of range. Start at the fixture's first reading.
  const amplitude = forward.relSpeedKph * 4 / 3.6;
  const rangeM = forward.rangeM + amplitude * Math.sin(phase);
  const relSpeedKph = forward.relSpeedKph * Math.cos(phase);
  return { leadPresent: forward.leadPresent, rangeM, relSpeedKph };
}

export function replayTelemetryAt(segment: ReplaySegment, seconds: number): ReplayTelemetry {
  const progress = seconds / segment.durationSec;
  const { graphs, telemetry } = segment;
  const forward = replayForwardAt(segment, seconds);
  const controls = replayControlsAt(segment, seconds);
  return {
    ...telemetry,
    setSpeedKph: controls.manual ? 0 : telemetry.setSpeedKph,
    speedLimitKph: segment.events.some((event) => event.kind === 'speedLimit' && seconds >= event.timeSec)
      ? 50 : telemetry.speedLimitKph,
    driveMode: controls.manual ? 'manual' : telemetry.driveMode,
    lead: { present: forward.leadPresent, distanceM: forward.rangeM },
    alert: forward.leadPresent && forward.rangeM < 22 ? { code: 'gap', tone: 'warning' } : telemetry.alert,
    speedKph: Math.round(sampleReplaySeries(graphs.speed, progress) ?? telemetry.speedKph),
    followingGapSec: sampleReplaySeries(graphs.gap, progress) ?? telemetry.followingGapSec,
  };
}

// report.py groups successive threshold crossings less than 1.5 s apart.
// One-second fixtures need only coalesce adjacent samples of the same sign.
function accelerationEvents(speed: readonly number[]) {
  const events: ReplayEvent[] = [];
  let current: ReplayEvent | undefined;
  for (let index = 1; index < speed.length; index++) {
    const acceleration = (speed[index] - speed[index - 1]) / 3.6;
    if (acceleration < 1.5 && acceleration > -2) {
      current = undefined;
      continue;
    }
    if (current?.peak === undefined || Math.sign(current.peak) !== Math.sign(acceleration)) {
      current = {
        id: 'acceleration-' + index, timeSec: index,
        kind: acceleration > 0 ? 'overAccel' : 'overDecel',
        severity: 'warning', peak: acceleration,
      };
      events.push(current);
    } else if (Math.abs(acceleration) > Math.abs(current.peak)) {
      current.peak = acceleration;
    }
    if (acceleration >= 2.5 || acceleration <= -3) {
      current.kind = acceleration > 0 ? 'hardAccel' : 'hardBrake';
      current.severity = 'danger';
    }
  }
  for (const event of events) event.peak = Number(event.peak!.toFixed(2));
  return events;
}

/** Limit the longer Drive demo timeline to the actual recording selected in Logs. */
export function recordedSegment(segment: ReplaySegment): ReplaySegment {
  const durationSec = segment.recordingDurationSec;
  if (!durationSec || durationSec <= 0 || durationSec >= segment.durationSec) return segment;
  const ratio = durationSec / segment.durationSec;
  // Log clips use the same one-second clock as the full demo. Keep the exact
  // endpoint instead of stretching the last available graph sample to fit.
  const clip = (values: number[]) => values.length === 0 ? [] : Array.from(
    { length: durationSec + 1 },
    (_, second) => sampleReplaySeries(values, second / segment.durationSec)!,
  );
  const events = segment.events.filter((event) => event.timeSec < durationSec);
  const speed = clip(segment.graphs.speed);
  if (segment.pedalSampleKph) {
    const start = 34 + (segment.index % 3) * 4;
    segment.pedalSampleKph.forEach((offset, index) => {
      if (start + index < speed.length - 1) speed[start + index] += offset;
    });
    events.push(...accelerationEvents(speed).filter((event) => event.timeSec < durationSec));
    events.sort((a, b) => a.timeSec - b.timeSec);
  }
  return {
    ...segment,
    durationSec,
    events,
    graphs: { speed, steering: clip(segment.graphs.steering), gap: clip(segment.graphs.gap) },
    analysis: {
      samples: Math.round(segment.analysis.samples * ratio),
      eventCount: events.length,
      maxSpeedKph: speed.length ? Math.round(Math.max(...speed)) : segment.analysis.maxSpeedKph,
      avgSpeedKph: speed.length ? Math.round(speed.reduce((sum, n) => sum + n, 0) / speed.length) : segment.analysis.avgSpeedKph,
    },
  };
}

/** Integrate the same clipped, linearly interpolated trace shown in the player. */
export function summarizeRecordedTrip(segments: readonly ReplaySegment[]): TripSummary | null {
  if (!segments.length) return null;
  const events: TripSummary['events'] = [];
  let durationSec = 0;
  let distanceKm = 0;
  let maxSpeedKph = 0;
  let samples = 0;
  let endEpoch = 0;
  const metrics = {
    autoSec: 0, activeSec: 0, autoKm: 0, gasSec: 0, brakeSec: 0, overrideSec: 0, overrides: 0,
    disengagements: 0, stopSec: 0, stops: 0, warnings: 0, maxLatAccel: 0, corners: 0,
  };
  let manual = false, override = false, stopped = false, cornering = false;
  for (const source of segments) {
    const segment = recordedSegment(source);
    const speed = segment.graphs.speed;
    if (speed.length < 2 || segment.durationSec <= 0) return null;
    // Endpoints bound intervals. Counting both as full samples overstates distance.
    const hoursPerInterval = segment.durationSec / (speed.length - 1) / 3600;
    for (let i = 0; i < speed.length; i++) {
      if (!Number.isFinite(speed[i])) return null;
      maxSpeedKph = Math.max(maxSpeedKph, speed[i]);
      if (i === 0) continue;
      const dt = hoursPerInterval * 3600;
      const kph = (speed[i - 1] + speed[i]) / 2;
      const km = kph * hoursPerInterval;
      const controls = replayControlsAt(segment, (i - 0.5) * dt);
      distanceKm += km;
      if (!controls.manual) {
        metrics.autoSec += dt;
        metrics.autoKm += km;
      }
      if (controls.active) metrics.activeSec += dt;
      if (controls.gas) metrics.gasSec += dt;
      if (controls.brake) metrics.brakeSec += dt;
      if (controls.override) metrics.overrideSec += dt;
      if (controls.manual && !manual) metrics.disengagements++;
      if (controls.override && !override) metrics.overrides++;
      if (kph === 0) {
        metrics.stopSec += dt;
        if (!stopped) metrics.stops++;
      }
      // Demo steering ratio and wheelbase for the route report's lateral estimate.
      const angle = sampleReplaySeries(segment.graphs.steering, (i - 0.5) / (speed.length - 1));
      if (angle !== undefined) {
        const lat = Math.abs((kph / 3.6) ** 2 * Math.tan(angle * Math.PI / 180 / 15) / 2.8);
        metrics.maxLatAccel = Math.max(metrics.maxLatAccel, lat);
        if (lat >= 3 && !cornering) metrics.corners++;
        cornering = lat >= 3;
      }
      stopped = kph === 0;
      manual = controls.manual;
      override = controls.override;
    }
    for (const event of segment.events) {
      if (event.severity !== 'info') metrics.warnings++;
      events.push({ ...event, segmentId: segment.id, index: segment.index, epoch: segment.startEpoch + event.timeSec });
    }
    durationSec += segment.durationSec;
    samples += segment.analysis.samples;
    endEpoch = segment.startEpoch + segment.durationSec;
  }
  return {
    ...metrics,
    durationSec,
    distanceKm,
    avgSpeedKph: distanceKm * 3600 / durationSec,
    maxSpeedKph,
    events,
    segmentCount: segments.length,
    samples,
    startEpoch: segments[0].startEpoch,
    endEpoch,
  };
}
