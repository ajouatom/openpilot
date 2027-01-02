// Every word of the 3D view: its key in js/translations and what is written without one.
const WORDS = Object.freeze({
  both: ['drive_3d_state_both', 'Steering · Gap hold'], steer: ['drive_3d_state_steer', 'Steering'], hold: ['drive_3d_state_hold', 'Gap hold'], manual: ['drive_3d_state_manual', 'Manual driving'],
  set: ['drive_3d_set', 'Set {speed}'], gap: ['drive_3d_gap', 'Gap {level}'], arrival: ['drive_3d_arrival', 'arrival'], hours: ['drive_3d_hours', 'h'], minutes: ['drive_3d_minutes', 'min'],
  turn1: ['drive_3d_turn_left', 'Turn left'], turn2: ['drive_3d_turn_right', 'Turn right'], turn3: ['drive_3d_keep_left', 'Keep left'], turn4: ['drive_3d_keep_right', 'Keep right'],
  turn5: ['drive_3d_roundabout', 'Roundabout'], turn7: ['drive_3d_uturn', 'U-turn'], turn8: ['drive_3d_arrive', 'Destination'], straight: ['drive_3d_straight', 'Straight on'],
  autoView: ['drive_3d_auto_view', 'Auto view'], connecting: ['drive_3d_connecting', 'Connecting to the comma…'], carOff: ['drive_3d_car_off', 'Connected. The road appears when the car is on.'],
  late: ['drive_3d_late', 'Waiting for the drive data…'], lost: ['drive_3d_lost', 'Connection lost. Trying again…'], failed: ['drive_3d_failed', 'This browser cannot draw the 3D view.'],
});
/** say(name, values): that word in the page's language. */
export const wordsOf = (target) => (name, values = {}) => {
  const [key, plain] = WORDS[name];
  return (target.getUIText?.(key, plain) || plain).replace(/\{(\w+)\}/g, (all, k) => (k in values ? String(values[k]) : all));
};
export const stateWord = (long, lat) => (long && lat ? 'both' : lat ? 'steer' : long ? 'hold' : 'manual');
export const turnWord = (info) => (`turn${info}` in WORDS ? `turn${info}` : 'straight');
/** Seconds as [[value, unit], ...]: [['1', 'h'], ['23', 'min']]. */
export function timeParts(seconds, say) {
  const minutes = Math.round(seconds / 60), hours = Math.floor(minutes / 60);
  return hours ? [[String(hours), say('hours')], [String(minutes % 60), say('minutes')]] : [[String(minutes), say('minutes')]];
}
