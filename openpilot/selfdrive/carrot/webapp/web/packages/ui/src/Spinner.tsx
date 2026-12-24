export interface SpinnerProps {
  size?: 'sm' | 'md' | 'lg';
  class?: string;
}

export function Spinner(props: SpinnerProps) {
  return (
    <span
      class={`cw-spinner cw-spinner--${props.size ?? 'md'}${props.class ? ` ${props.class}` : ''}`}
      aria-hidden="true"
    />
  );
}

export const spinnerMeta = {
  name: 'Spinner',
  status: 'alpha',
  summary: '짧은 대기의 회전 표시. 상태 문구는 호출자가 role=status로 함께 제공한다.',
  tokens: ['spinner.size.*', 'spinner.track', 'spinner.active', 'spinner.stroke', 'spinner.duration'],
} as const;
