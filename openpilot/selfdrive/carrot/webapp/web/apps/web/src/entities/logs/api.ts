import { mockMs, readWebMock } from '@/shared/lib';
import { LOGS_FIXTURE } from './fixture';
import type { LogsSnapshot } from './types';

export interface LogsGateway {
  loadLogs(): Promise<LogsSnapshot>;
}

function createFixtureLogsGateway(): LogsGateway {
  return {
    loadLogs() {
      const delay = mockMs(readWebMock().logsDelayMs, 160);
      return new Promise<LogsSnapshot>((resolve, reject) => {
        window.setTimeout(() => {
          if (readWebMock().failLogs) {
            reject(new Error('Fixture logs snapshot failed'));
            return;
          }
          resolve(LOGS_FIXTURE);
        }, delay);
      });
    },
  };
}

// The real implementation will call the 7000 recording API with the same
// snapshot shape. UI and entity consumers only use this gateway boundary.
export const logsGateway: LogsGateway = createFixtureLogsGateway();
