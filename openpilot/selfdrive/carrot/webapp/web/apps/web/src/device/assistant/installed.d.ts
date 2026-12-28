// The installed web's own assistant (carrot/web/src/features/tools) runs here unchanged.
declare module '*/web/src/features/tools/assistant.js' {
  export function openAssistantDialog(): void;
}

declare module '*/web/src/features/tools/assistant_drive.js' {
  export function driveAccessEnabled(): boolean;
  export function executeDriveCommand(command: unknown): Promise<unknown>;
}

declare module '*/web/src/features/tools/spoken_setting.js' {
  type Item = { name: string; title: string; etitle: string; min?: number; max?: number };
  export function assignSpokenSetting(
    spoken: string, value: number, id: string, expires: number, deps?: { catalog?: () => Promise<Item[]> },
  ): Promise<unknown>;
}

declare module '*/web/src/features/tools/local_voice.js' {
  import type { assignSpokenSetting } from '*/web/src/features/tools/spoken_setting.js';
  export function createLocalVoice(
    openSetting: (name: string) => Promise<string>, driveEnabled: () => boolean, drive: (command: unknown) => Promise<unknown>,
    now: () => number, assign: typeof assignSpokenSetting,
  ): object;
}
