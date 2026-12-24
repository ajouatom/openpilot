import { mockMs, readWebMock } from '@/shared/lib';
import type { DriveSnapshot } from './types';

export interface DriveGateway {
  loadSnapshot(): Promise<DriveSnapshot>;
}

/** 실제 어댑터 연결 전에는 빈 스냅샷만 돌려준다. 화면에 임의 수치를 만들지 않는다. */
function emptySnapshot(): DriveSnapshot {
  return {
    telemetry: null,
    navigation: null,
    insights: null,
  };
}

/**
 * Drive 슬라이스용 자리표시 게이트웨이. 지연·실패 상태 검증만 담당하고
 * 실제 7000 API/WS telemetry 어댑터가 준비되면 이 구현을 교체한다.
 */
function createPendingDriveGateway(): DriveGateway {
  return {
    loadSnapshot() {
      const mock = readWebMock();
      const delay = mockMs(mock.driveDelayMs, 32);
      return new Promise<DriveSnapshot>((resolve, reject) => {
        window.setTimeout(() => {
          if (readWebMock().failDrive) {
            reject(new Error('Drive snapshot is unavailable'));
            return;
          }
          resolve(emptySnapshot());
        }, delay);
      });
    },
  };
}

export const driveGateway: DriveGateway = createPendingDriveGateway();

export function loadDriveSnapshot(): Promise<DriveSnapshot> {
  return driveGateway.loadSnapshot();
}
