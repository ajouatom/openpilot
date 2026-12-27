import type { JSX } from '@solidjs/web';

export type BadgeTone = 'neutral' | 'accent' | 'success' | 'warning' | 'danger';

export interface BadgeProps {
  children?: JSX.Element;
  tone?: BadgeTone;
  class?: string;
}

export function Badge(props: BadgeProps) {
  const tone = () => props.tone ?? 'neutral';
  return (
    <span class={`cw-badge cw-badge--${tone()}${props.class ? ` ${props.class}` : ''}`}>{props.children}</span>
  );
}

export const badgeMeta = {
  name: 'Badge',
  status: 'alpha',
  summary: '짧은 상태·위험도 라벨. 색만으로 의미를 전달하지 않고 텍스트와 함께 쓴다.',
  tokens: ['badge.bg.*', 'badge.fg.*', 'badge.padding.x/y', 'badge.radius', 'badge.font.*'],
} as const;
