import { createEffect, createMemo, createSignal, onSettled } from 'solid-js';
import { createHudOverlay, deriveVehicleHudPayload, type HudOverlay } from '@/widgets/drive-workspace/cluster-hud';
import { driveLayoutCopy } from '@/shared/lib/drive-copy';
import type { Locale } from '@/shared/lib/shell-copy';
import { createHold, fresh, holdMs, type Readings } from '../frame-sync';

/** Undefined until the vehicle speed is known. The panel has no way to show an unknown speed. */
export function hudReadings(readings: Partial<Readings>, isMetric: boolean) {
  const car = fresh(readings.carState);
  const cluster = car && 'vEgo' in car ? car.cluster : undefined;
  const speed = cluster?.speedMps ?? (car && 'vEgo' in car ? car.vEgo : undefined);
  if (!car || !('vEgo' in car) || speed == null) return;
  const steering = fresh(readings.controlsState);
  const control = fresh(readings.carControl);
  const state = fresh(readings.selfdriveState);
  const carrot = fresh(readings.carrotMan);
  const plan = fresh(readings.longitudinalPlan);
  const device = fresh(readings.deviceState);
  const enabled = state && 'enabled' in state ? state.enabled : undefined;
  const setSpeedKph = cluster?.setSpeedKph ?? (car.cruiseSpeedMps ? car.cruiseSpeedMps * 3.6 : undefined);
  const [fl, fr, rl, rr] = cluster?.tiresPsi ?? [];
  const temperatures = device && 'cpuTempC' in device ? device.cpuTempC.filter(value => value !== null) : [];
  return {
    // The rules for the cruise override, traffic light and lane mode stay in one place.
    ...deriveVehicleHudPayload({
      carState: {
        vCruiseCluster: setSpeedKph, gearShifter: car.gearShifter, gearStep: cluster?.gearStep,
        steeringAngleDeg: car.steeringAngleDeg, aEgo: car.aEgo,
        leftBlinker: cluster?.leftBlinker, rightBlinker: cluster?.rightBlinker,
        fuelGauge: cluster?.fuel, ureaGauge: cluster?.urea, tpms: { fl, fr, rl, rr },
        evModeValid: cluster?.evActive, evModeActive: cluster?.evActive,
        useLaneLineSpeed: cluster && (cluster.laneMode ? 1 : 0),
      },
      controlsState: steering && 'curvature' in steering ? steering : undefined,
      selfdriveState: { enabled },
      carrotMan: carrot && 'countdown' in carrot ? {
        desiredSpeed: carrot.desiredSpeedKph, desiredSource: carrot.desiredSource, trafficState: carrot.trafficLight,
      } : undefined,
      longitudinalPlan: plan && 'cruiseTargetKph' in plan ? {
        cruiseTarget: plan.cruiseTargetKph, trafficState: plan.trafficLight, myDrivingMode: plan.drivingMode,
      } : undefined,
    }),
    isMetric,
    vEgoKph: speed * 3.6,
    vSetKph: enabled === false ? undefined : setSpeedKph,
    tfGap: state && 'enabled' in state ? state.gap : undefined,
    speedLimitKph: carrot && 'countdown' in carrot ? carrot.speedLimitKph : undefined,
    latActive: !!control && 'latActive' in control && control.latActive,
    cpuTempMaxC: temperatures.length ? Math.max(...temperatures) : undefined,
  };
}

export function LiveHud(props: { readings?: Readings; metric: boolean; locale: Locale }) {
  let host!: HTMLDivElement;
  const [overlay, setOverlay] = createSignal<HudOverlay>();
  const hold = createHold();
  const [expired, setExpired] = createSignal(0);
  createEffect(() => !!props.readings, live => {
    if (live) return;
    const timer = setTimeout(() => setExpired(count => count + 1), holdMs);
    return () => clearTimeout(timer);
  });
  const data = createMemo(() => {
    expired();
    return hudReadings(hold(props.readings, performance.now()), props.metric);
  });
  const label = createMemo(() => {
    const sample = data();
    const title = driveLayoutCopy[props.locale].driveHudLabel;
    if (!sample) return title;
    const speed = new Intl.NumberFormat(props.locale, {
      style: 'unit', unit: props.metric ? 'kilometer-per-hour' : 'mile-per-hour', maximumFractionDigits: 0,
    }).format(props.metric ? sample.vEgoKph : sample.vEgoKph * 0.621371);
    return title + ' · ' + speed;
  });
  onSettled(() => {
    const hud = createHudOverlay(document);
    host.append(hud.root);
    hud.startLayout(window);
    setOverlay(hud);
    return () => hud.destroy();
  });
  createEffect(() => [overlay(), data()] as const, ([hud, sample]) => {
    if (!hud) return;
    if (!sample) return hud.deactivate();
    hud.update(sample);
    hud.activate();
  });
  return <div ref={host} class="drive-road__hud" hidden={!data()} role="img" aria-label={label()} />;
}
