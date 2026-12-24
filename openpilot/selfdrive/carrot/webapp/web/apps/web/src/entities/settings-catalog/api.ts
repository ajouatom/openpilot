import { mockMs, readWebMock } from '@/shared/lib';
import {
  defaultFavoritesFor,
  defaultValuesFor,
  settingsCatalog,
} from './model';
import type { SettingsSnapshot } from './types';

export interface SettingsGateway {
  loadSnapshot(): Promise<SettingsSnapshot>;
}

function createMockSettingsGateway(): SettingsGateway {
  return {
    loadSnapshot() {
      const mock = readWebMock();
      const delay = mockMs(mock.settingsDelayMs, 24);
      return new Promise<SettingsSnapshot>((resolve, reject) => {
        window.setTimeout(() => {
          if (readWebMock().failSettings) {
            reject(new Error('Mock settings snapshot failed'));
            return;
          }
          resolve({
            catalog: settingsCatalog,
            values: defaultValuesFor(settingsCatalog),
            favorites: defaultFavoritesFor(settingsCatalog),
          });
        }, delay);
      });
    },
  };
}

// The real implementation will call the Rust API snapshot endpoint with the
// same snapshot shape. UI/entity code only imports this gateway boundary.
export const settingsGateway: SettingsGateway = createMockSettingsGateway();

export function loadSettingsSnapshot(): Promise<SettingsSnapshot> {
  return settingsGateway.loadSnapshot();
}
