import { mockMs, readWebMock } from '@/shared/lib';

export const SCREEN_RECORDING_STORAGE_KEY = 'cw-web-screen-record-v1';

export interface RecordingGateway {
  loadRecording(): boolean;
  setRecording(recording: boolean): Promise<void>;
}

function createMockRecordingGateway(): RecordingGateway {
  return {
    loadRecording() {
      try {
        return localStorage.getItem(SCREEN_RECORDING_STORAGE_KEY) === '1';
      } catch {
        return false;
      }
    },
    setRecording(recording: boolean) {
      const delay = mockMs(readWebMock().recordingDelayMs, 240);
      return new Promise<void>((resolve, reject) => {
        window.setTimeout(() => {
          if (readWebMock().failRecording) {
            reject(new Error('Mock screen recording toggle failed'));
            return;
          }
          try {
            if (recording) localStorage.setItem(SCREEN_RECORDING_STORAGE_KEY, '1');
            else localStorage.removeItem(SCREEN_RECORDING_STORAGE_KEY);
          } catch {
            // The in-memory state still reflects the session.
          }
          resolve();
        }, delay);
      });
    },
  };
}

export const recordingGateway: RecordingGateway = createMockRecordingGateway();
