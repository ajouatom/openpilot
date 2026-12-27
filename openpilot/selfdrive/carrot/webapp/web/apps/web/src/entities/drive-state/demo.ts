import { createSignal } from 'solid-js';
import type { DriveNavigationSnapshot, DriveSnapshot } from './types';

export const [demoActive, setDemoActive] = createSignal(false);
export const [demoPaused, setDemoPaused] = createSignal(false);
export const [demoSeconds, setDemoSeconds] = createSignal(0);
export const [demoVideoFailed, setDemoVideoFailed] = createSignal(false);
export const mapReasons = ['ready', 'position', 'tiles', 'instruction', 'route_position', 'route_match', 'route_recalculating', 'slow', 'unavailable'] as const;
export type MapReason = typeof mapReasons[number];
export const [mapReason, setMapReason] = createSignal<MapReason>('ready');

const round = (v: number) => Math.round(v * 10) / 10;

// Local, repeatable fixture. SI units match carState, radarState and carrotMan.
// History is sampled from the same drive clock as the HUD, including a 60s pre-roll.
function sample(seconds: number) {
  const phase = ((seconds % 40) + 40) % 40;
  const vEgo = (47 + 9 * Math.sin(seconds / 5) + 3 * Math.cos(seconds / 2)) / 3.6;
  const aEgo = (1.8 * Math.cos(seconds / 5) - 1.5 * Math.sin(seconds / 2)) / 3.6;
  const carState = {
    vEgo, aEgo, steeringAngleDeg: 8 * Math.sin(seconds / 3) + 2 * Math.sin(seconds),
    gearShifter: 'D', leftBlinker: phase >= 7 && phase < 11, rightBlinker: phase >= 26 && phase < 30,
    brakePressed: aEgo < -0.52, tpms: { fl: 35, fr: 35, rl: 34, rr: 34 },
  };
  const radarState = { leadOne: { status: true, dRel: 23 + 10 * Math.cos(seconds / 6) } };
  const selfdriveState = { enabled: phase < 32, personality: 1 };
  const carrotMan = { nRoadLimitSpeed: 60, xPosSpeed: carState.vEgo * 3.6 };
  return { carState, radarState, selfdriveState, carrotMan };
}

export function demoSnapshot(seconds: number): DriveSnapshot {
  const { carState: car, radarState, selfdriveState, carrotMan } = sample(seconds);
  const lead = radarState.leadOne;
  const gap = round(lead.dRel / car.vEgo);
  const history = Array.from({ length: 61 }, (_, i) => sample(seconds + i - 60));
  const speeds = history.map(({ carState }) => round(carState.vEgo * 3.6));
  return {
    telemetry: {
      speedKph: Math.round(carrotMan.xPosSpeed), speedLimitKph: carrotMan.nRoadLimitSpeed,
      setSpeedKph: selfdriveState.enabled ? 60 : 0, isMetric: true, gear: car.gearShifter,
      followingGapSec: gap, followingGapLevel: selfdriveState.personality + 1,
      driveMode: selfdriveState.enabled ? 'cruise' : 'manual',
      lead: { present: lead.status, distanceM: round(lead.dRel) },
      alert: gap < 1 ? { code: 'gap', tone: 'warning' } : null,
      signals: {
        steeringAngleDeg: round(car.steeringAngleDeg), aEgo: round(car.aEgo),
        leftBlinker: car.leftBlinker, rightBlinker: car.rightBlinker, brakePressed: car.brakePressed,
        tpms: car.tpms, latActive: selfdriveState.enabled,
        cpuTempMaxC: Math.round(58 + 3 * Math.sin(seconds / 8)), speedLimitKph: carrotMan.nRoadLimitSpeed,
      },
    },
    navigation: null,
    insights: {
      avgSpeedKph: round(speeds.slice(-30).reduce((sum, value) => sum + value, 0) / 30),
      gapSec: gap, steeringAngleDeg: round(car.steeringAngleDeg), acceleration: round(car.aEgo),
      leadDistanceM: round(lead.dRel), speedSeries: speeds,
      steerSeries: history.map(({ carState }) => round(carState.steeringAngleDeg)),
      accelerationSeries: history.map(({ carState }) => round(carState.aEgo)),
      gapSeries: history.map(({ carState, radarState }) => round(radarState.leadOne.dRel / carState.vEgo)),
    },
  };
}

// Integral of the fixture speed, in metres. Remains deterministic after a pause or reconnect.
function distanceAt(s: number) {
  return (47 * s - 45 * Math.cos(s / 5) + 6 * Math.sin(s / 2)) / 3.6;
}

export function demoNavigation(distanceKm: number, etaMin: number, start: number, now: number): DriveNavigationSnapshot {
  const travelled = Math.max(0, distanceAt(now) - distanceAt(start));
  const nGoPosDist = Math.max(0, Math.round(distanceKm * 1000 - travelled));
  const xDistToTurn = Math.min(nGoPosDist, Math.ceil(350 - travelled % 350));
  const maneuver = (['straight', 'left', 'right'] as const)[Math.floor(travelled / 350) % 3];
  const progress = 1 - nGoPosDist / (distanceKm * 1000);
  return { maneuver, distanceM: xDistToTurn, etaMin: Math.ceil(etaMin * (1 - progress)), remainingM: nGoPosDist, progress };
}
