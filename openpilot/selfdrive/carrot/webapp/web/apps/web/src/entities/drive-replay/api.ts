import { mockMs, readWebMock } from '@/shared/lib';
import { recordingFixtures } from '@/shared/lib/recording-fixtures';
import { summarizeRecordedTrip } from './model';
import type { ReplaySegment, TripSummary } from './types';

export interface ReplayGateway {
  loadSegment(id: string): Promise<ReplaySegment>;
}

interface MockSegmentSource {
  durationSec: number;
  speedKph: number;
  setSpeedKph: number;
  avgSpeedKph: number;
  maxSpeedKph: number;
  gapSec: number;
  leadRangeM: number;
  relSpeedKph: number;
  samples: number;
  events: ReplaySegment['events'];
  speed: number[];
  steering: number[];
  gap: number[];
}

const SEGMENT_SOURCES: readonly MockSegmentSource[] = [
  {
    durationSec: 180,
    speedKph: 46,
    setSpeedKph: 60,
    avgSpeedKph: 44,
    maxSpeedKph: 58,
    gapSec: 2.4,
    leadRangeM: 26.4,
    relSpeedKph: -6,
    samples: 3600,
    events: [
      { id: 'e1', timeSec: 22, kind: 'speedLimit', severity: 'info' },
      { id: 'e2', timeSec: 62, kind: 'leadCutIn', severity: 'warning' },
      { id: 'e3', timeSec: 104, kind: 'laneChange', side: 'left', severity: 'info' },
      { id: 'e4', timeSec: 146, kind: 'hardBrake', severity: 'danger' },
    ],
    speed: [42, 44, 46, 47, 49, 50, 48, 47, 49, 52, 50, 46],
    steering: [1, -2, 2, 4, -1, -3, 1, 2, -2, 0, 2, -1],
    gap: [2.2, 2.3, 2.4, 2.5, 2.4, 2.2, 2.0, 2.1, 2.4, 2.6, 2.5, 2.4],
  },
  {
    durationSec: 150,
    speedKph: 52,
    setSpeedKph: 60,
    avgSpeedKph: 49,
    maxSpeedKph: 63,
    gapSec: 2.1,
    leadRangeM: 31.8,
    relSpeedKph: 4,
    samples: 3000,
    events: [
      { id: 'e1', timeSec: 18, kind: 'laneChange', side: 'right', severity: 'info' },
      { id: 'e2', timeSec: 74, kind: 'speedLimit', severity: 'info' },
      { id: 'e3', timeSec: 118, kind: 'hardBrake', severity: 'danger' },
    ],
    speed: [46, 48, 51, 54, 55, 53, 51, 50, 53, 56, 54, 51],
    steering: [0, 2, 3, -1, -2, 1, 2, -1, -2, 1, 2, 0],
    gap: [2.3, 2.2, 2.1, 2.0, 2.1, 2.2, 2.3, 2.2, 2.0, 1.9, 2.0, 2.1],
  },
  {
    durationSec: 120,
    speedKph: 38,
    setSpeedKph: 50,
    avgSpeedKph: 36,
    maxSpeedKph: 49,
    gapSec: 2.8,
    leadRangeM: 34.2,
    relSpeedKph: -12,
    samples: 2400,
    events: [
      { id: 'e1', timeSec: 32, kind: 'leadCutIn', severity: 'warning' },
      { id: 'e2', timeSec: 96, kind: 'laneChange', side: 'left', severity: 'info' },
    ],
    speed: [36, 38, 40, 42, 41, 39, 38, 40, 43, 42, 39, 37],
    steering: [-1, 1, 2, -1, -2, 1, 0, 2, 3, 1, -1, 0],
    gap: [2.5, 2.6, 2.8, 2.9, 2.8, 2.7, 2.6, 2.8, 3.0, 2.9, 2.8, 2.8],
  },
];

function buildSegment(trip: typeof recordingFixtures[number], position: number): ReplaySegment {
  const recording = trip.segments[position];
  // Mock telemetry samples repeat across trips. Identity, clock and navigation do not.
  const source = SEGMENT_SOURCES[position % SEGMENT_SOURCES.length];
  return {
    id: recording.replaySegmentId,
    index: position + 1,
    total: trip.segments.length,
    startEpoch: recording.startEpoch,
    startedAt: new Date(recording.startEpoch * 1000).toTimeString().slice(0, 8),
    durationSec: source.durationSec,
    // Later recordings exercise the four acceleration bands in the route report.
    // One-second speed offsets around a manual intervention, with no net distance change.
    pedalSampleKph: position < SEGMENT_SOURCES.length ? undefined : [
      [3, 6, -6, -3], [2, 4, -4, -2], [-3, -6, 6, 3], [-2, -4, 4, 2],
    ][position % 4],
    recordingDurationSec: recording.endEpoch - recording.startEpoch,
    telemetry: {
      speedKph: source.speedKph,
      setSpeedKph: source.setSpeedKph,
      speedLimitKph: 60,
      followingGapSec: source.gapSec,
      followingGapLevel: 1 + (position % 3),
      gear: 'D',
      driveMode: 'cruise',
      lead: { present: true, distanceM: source.leadRangeM },
      alert: null,
    },
    graphs: {
      speed: [...source.speed],
      steering: [...source.steering],
      gap: [...source.gap],
    },
    events: source.events.map((event) => ({ ...event })),
    forward: {
      leadPresent: true,
      rangeM: source.leadRangeM,
      relSpeedKph: source.relSpeedKph,
    },
    analysis: {
      samples: source.samples,
      maxSpeedKph: source.maxSpeedKph,
      avgSpeedKph: source.avgSpeedKph,
      eventCount: source.events.length,
    },
    prevId: trip.segments[position - 1]?.replaySegmentId ?? null,
    nextId: trip.segments[position + 1]?.replaySegmentId ?? null,
  };
}

/** Resolve the complete recording in recorder order, independent of the player and list selection. */
export function summarizeTrip(route: string, skipped: readonly string[] = []): (TripSummary & { totalSegmentCount: number }) | null {
  const trip = recordingFixtures.find((entry) => entry.route === route);
  if (!trip) return null;
  const segments: ReplaySegment[] = [];
  trip.segments.forEach((recording, index) => {
    // A video without a replay source contributes neither samples nor time.
    if (!recording?.replaySegmentId || skipped.includes(recording.replaySegmentId) || !(recording.endEpoch > recording.startEpoch)) return;
    segments.push(buildSegment(trip, index));
  });
  const summary = summarizeRecordedTrip(segments);
  return summary && { ...summary, totalSegmentCount: trip.segments.length };
}

export function loadTripSummary(route: string, signal: AbortSignal) {
  return new Promise<ReturnType<typeof summarizeTrip>>((resolve, reject) => {
    const timer = window.setTimeout(() => {
      const mock = readWebMock();
      if (mock.failReplay) reject(new Error('Mock report failed'));
      else resolve(summarizeTrip(route, mock.skipReplayIds));
    }, mockMs(readWebMock().replayDelayMs, 80));
    signal.addEventListener('abort', () => {
      window.clearTimeout(timer);
      reject(signal.reason);
    }, { once: true });
  });
}

function createMockReplayGateway(): ReplayGateway {
  return {
    loadSegment(id: string) {
      const mock = readWebMock();
      const delay = mockMs(mock.replayDelayMs, 80);
      return new Promise<ReplaySegment>((resolve, reject) => {
        window.setTimeout(() => {
          if (readWebMock().failReplay) {
            reject(new Error('Mock replay failed'));
            return;
          }
          for (const trip of recordingFixtures) {
            const index = trip.segments.findIndex((item) => item.replaySegmentId === id);
            if (index >= 0) {
              resolve(buildSegment(trip, index));
              return;
            }
          }
          reject(new Error('Replay segment not found'));
        }, delay);
      });
    },
  };
}

export const replayGateway: ReplayGateway = createMockReplayGateway();
