import type { MountCheck, MountWay } from './model';

const ARROW = 'M12 19V5M6 11l6-6 6 6';
const TURN = 'M3 12a9 9 0 1 0 9-9 9.75 9.75 0 0 0-6.74 2.74L3 8M3 3v5h5';
const paths: Record<MountWay, [string, string]> = {
  Up: [ARROW, ''], Right: [ARROW, 'rotate(90 12 12)'], Down: [ARROW, 'rotate(180 12 12)'], Left: [ARROW, 'rotate(270 12 12)'],
  Ccw: [TURN, ''], Cw: [TURN, 'matrix(-1 0 0 1 24 0)'],
};

export function WayIcon(props: { check: MountCheck }) {
  const shape = () => props.check.close ? ['m5 12.5 4.5 4.5L19 7', ''] : paths[props.check.way];
  return (
    <svg class="mount-icon" viewBox="0 0 24 24" aria-hidden="true">
      <path d={shape()[0]} transform={shape()[1]} />
    </svg>
  );
}
