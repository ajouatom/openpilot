import type { DriveTelemetry } from '@/entities/drive-state';

/**
 * Legacy Carrot Vision HUD 레이어 어댑터.
 * ./legacy/hud는 기기 계기판과 같은 그림을 빌드할 때 가져온다.
 * 연결되지 않은 로비와 사용자가 명시적으로 시작한 모의 세션을 구분한다.
 */
export interface LegacyHudOverlay {
  activate(): boolean;
  deactivate(): boolean;
  update(payload: Record<string, unknown>): boolean;
  relayout(viewport?: { width?: number; height?: number }): boolean;
  destroy(): boolean;
  startLayout?(target?: unknown): boolean;
}

/**
 * 실제 DriveTelemetry에 있는 값만 legacy mapPayload 페이로드로 변환한다.
 * 텔레메트리에 없는 조향각·가속도·연료·TPMS·교통신호·네트워크·CPU 온도 등은
 * 임의 상수로 채우지 않고 생략해 해당 HUD 위젯이 숨겨지도록 둔다.
 */
export function buildLegacyHudPayload(telemetry: DriveTelemetry, obd?: DemoObdPayload | null): Record<string, unknown> {
  return {
    ...telemetry.signals,
    tpms: obd ?? telemetry.signals?.tpms,
    vEgoKph: telemetry.speedKph,
    vSetKph: telemetry.setSpeedKph,
    tfGap: telemetry.followingGapLevel,
    gear: telemetry.gear,
    speedLimitKph: telemetry.speedLimitKph,
    isMetric: telemetry.isMetric,
  };
}

/** Same optional fields as the BLE obdData bridge. Never add to replay samples. */
export function demoObdPayload(telemetry: DriveTelemetry | null | undefined, connected: boolean) {
  if (!connected || !telemetry?.signals) return null;
  const obdData = {
    tires: [
      { pressurePsi: 35.4, temperatureC: 27 }, { pressurePsi: 35.1, temperatureC: 26 },
      { pressurePsi: 34.2, temperatureC: 26 }, { pressurePsi: 33.8, temperatureC: 25 },
    ],
    packVoltage: 376, packPower: Math.round(11 + telemetry.signals.aEgo * 28), battTempMax: 28,
    availDischargePower: 126, availChargePower: 58,
  };
  const [fl, fr, rl, rr] = obdData.tires.map((tire) => tire.pressurePsi);
  return {
    obd: true, fl, fr, rl, rr, temp: obdData.tires.map((tire) => tire.temperatureC),
    batt: obdData.battTempMax, volt: obdData.packVoltage, power: obdData.packPower,
    limitOut: obdData.availDischargePower, limitIn: obdData.availChargePower,
  };
}
type DemoObdPayload = ReturnType<typeof demoObdPayload>;
