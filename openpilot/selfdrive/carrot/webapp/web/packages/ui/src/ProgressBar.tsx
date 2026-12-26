export interface ProgressBarProps {
  /** Leave out while the amount done is unknown. */
  value?: number;
  max?: number;
  ariaLabel: string;
  class?: string;
}

export function ProgressBar(props: ProgressBarProps) {
  const max = () => {
    const raw = props.max ?? 100;
    return Number.isFinite(raw) && raw > 0 ? raw : 100;
  };
  const clamped = () => {
    const raw = Number(props.value);
    if (!Number.isFinite(raw)) return 0;
    return Math.min(max(), Math.max(0, raw));
  };
  const percent = () => Math.round((clamped() / max()) * 100);

  return (
    <div
      class={`cw-progress${props.class ? ` ${props.class}` : ''}`}
      role="progressbar"
      aria-label={props.ariaLabel}
      aria-valuemin={0}
      aria-valuemax={max()}
      aria-valuenow={props.value === undefined ? undefined : clamped()}
      data-indeterminate={props.value === undefined ? '' : undefined}
    >
      <span class="cw-progress__bar" style={props.value === undefined ? undefined : { width: `${percent()}%` }} />
    </div>
  );
}

export const progressBarMeta = {
  name: 'ProgressBar',
  status: 'alpha',
  summary: '비율·분포·진행도를 나타내는 막대. 텍스트 수치와 함께 표시한다.',
  tokens: ['progress.track', 'progress.active', 'progress.height', 'progress.radius', 'progress.bar.*'],
} as const;
