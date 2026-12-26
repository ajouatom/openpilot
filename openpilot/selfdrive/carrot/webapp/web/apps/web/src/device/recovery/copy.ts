type Question = readonly [title: string, message: string, confirm: string];

/** The 6999 page has always shown these names and questions in English, whatever the language. */
export const recoveryCopy = {
  tools: 'Tools',
  reconnect: 'Reconnect',
  keys: { clear: 'Clear', detach: 'Detach', copy: 'Copy', paste: 'Paste' },
  tool: {
    push: 'CWP Push', download: 'download tmux log', send: 'send tmux log', rebuild: 'rebuild', reboot: 'reboot',
  },
  push: { ready: undefined, unregistered: 'Not registered', unavailable: 'Unavailable' },
  rebuild: ['rebuild', 'Clean the build cache and reboot.\n\nA full clean build runs on the next boot (several minutes).', 'Rebuild'] as Question,
  reboot: ['Reboot', 'The device will restart immediately.', 'Next'] as Question,
  rebootAgain: ['Confirm reboot', 'Really reboot the device?', 'Reboot'] as Question,
  pushed: (on: boolean) => 'CWP Push ' + (on ? 'on' : 'off'),
  captured: 'tmux log captured',
  sent: 'tmux log sent to server',
  restarting: 'Rebooting...',
  failed: 'failed',
} as const;

export type { Question };
