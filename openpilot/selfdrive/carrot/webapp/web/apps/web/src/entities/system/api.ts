import { mockMs, readWebMock } from '@/shared/lib';
import { SYSTEM_MOCK } from './mock';
import type { SystemCatalog } from './types';

export interface SystemGateway {
  loadSystem(): Promise<SystemCatalog>;
}

function createMockSystemGateway(): SystemGateway {
  return {
    loadSystem() {
      const delay = mockMs(readWebMock().systemDelayMs, 160);
      return new Promise<SystemCatalog>((resolve, reject) => {
        window.setTimeout(() => {
          if (readWebMock().failSystem) {
            reject(new Error('Mock system catalog failed'));
            return;
          }
          resolve(SYSTEM_MOCK);
        }, delay);
      });
    },
  };
}

// The real implementation will call the 7000 system API with the same catalog
// shape and wire action execution separately. UI only consumes this gateway.
export const systemGateway: SystemGateway = createMockSystemGateway();
