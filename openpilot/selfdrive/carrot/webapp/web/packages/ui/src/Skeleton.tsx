import { Show } from 'solid-js';

export interface SkeletonProps {
  /** A single line, two lines of copy, or media sized by the surrounding layout. */
  shape?: 'line' | 'text' | 'block';
  class?: string;
}

/** Decorative only. Keep the status message outside the busy region. */
export function Skeleton(props: SkeletonProps) {
  return (
    <span aria-hidden="true" class={'cw-skeleton cw-skeleton--' + (props.shape ?? 'line') + (props.class ? ' ' + props.class : '')}>
      <span class="cw-skeleton__fill" />
      <Show when={props.shape === 'text'}><span class="cw-skeleton__fill" /></Show>
    </span>
  );
}

export const skeletonMeta = {
  name: 'Skeleton',
  status: 'alpha',
  summary: '내용이 도착할 자리에 글줄이나 미디어 윤곽을 표시합니다.',
  tokens: ['skeleton.*'],
} as const;
