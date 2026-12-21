// Preview of terminal/support_owner.js. Values are local to this view.
export const supportOptions = {
  minutes: [15, 30, 60],
  seconds: [15, 30, 60, 120],
};
export function sampleCommands(path: string, initial: string, commit = '04c3bc808') {
  const commands = new Map([
    ['pwd', path],
    ['ls', 'common/  selfdrive/  system/  tools/'],
    ['whoami', 'demo'],
    ['git status --short --branch', initial.split('\n')[1]],
    ['git rev-parse --short HEAD', commit],
    ['uptime', initial.split('\n')[3]],
  ]);
  commands.set('help', [...commands.keys(), 'help', 'clear', 'exit'].join('\n'));
  return commands;
}
