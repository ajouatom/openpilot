import { Show, createEffect, createMemo, createSignal, createUniqueId } from 'solid-js';
import { Button } from './Button';
import { Dialog } from './Dialog';

export interface NumberFieldProps {
  value: number;
  min: number;
  max: number;
  step?: number;
  unit?: string;
  /** Accessible name for the value button, dialog title, and steppers. */
  label: string;
  decreaseLabel: string;
  increaseLabel: string;
  multiplierLabel?: string;
  cancelLabel: string;
  applyLabel: string;
  invalidLabel: string;
  closeLabel: string;
  /** Optional step multiplier cycle (e.g. [1, 5, 10, 50]). */
  multipliers?: readonly number[];
  /** Optional controlled index in the original cycle. */
  multiplierIndex?: number;
  onMultiplierChange?: (index: number) => void;
  disabled?: boolean;
  size?: 'sm' | 'md';
  onChange: (value: number) => void;
}

function decimalsOf(step: number): number {
  const text = String(step);
  const dot = text.indexOf('.');
  return dot >= 0 ? text.length - dot - 1 : 0;
}

function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}

export function NumberField(props: NumberFieldProps) {
  const step = () => (props.step && props.step > 0 ? props.step : 1);
  const format = (value: number) => {
    const decimals = decimalsOf(step());
    if (!decimals) return String(value);
    // A converted reading can be more precise than a single button increment.
    const rounded = value.toFixed(decimals);
    return Math.abs(Number(rounded) - value) <= Number.EPSILON * Math.max(1, Math.abs(value))
      ? rounded : String(value);
  };

  const [open, setOpen] = createSignal(false);
  const [draft, setDraft] = createSignal(format(props.value));
  const [invalid, setInvalid] = createSignal(false);
  const errorId = createUniqueId();
  const rangeId = createUniqueId();
  const [multIndex, setMultIndex] = createSignal(0);
  let inputRef: HTMLInputElement | undefined;

  createEffect(
    () => props.label,
    () => {
      setMultIndex(0);
    },
  );

  const activeMultipliers = createMemo(() => {
    const raw = props.multipliers;
    if (!raw || raw.length <= 1) return [1];
    const span = Math.abs(props.max - props.min);
    const filtered = raw.filter((m) => m === 1 || (m > 1 && step() * m <= span / 2));
    return filtered.length > 1 ? filtered : [1];
  });

  const multiplier = () => {
    const list = activeMultipliers();
    if (props.multiplierIndex != null) {
      const requested = props.multipliers?.[props.multiplierIndex];
      return requested && list.includes(requested) ? requested : 1;
    }
    return list[multIndex() % list.length] ?? 1;
  };

  const cycleMultiplier = () => {
    const list = activeMultipliers();
    if (!props.multipliers || list.length <= 1) return;
    const next = (list.indexOf(multiplier()) + 1) % list.length;
    if (props.multiplierIndex == null) setMultIndex(next);
    props.onMultiplierChange?.(props.multipliers.indexOf(list[next]));
  };

  createEffect(
    () => open(),
    (isOpen) => {
      if (!isOpen) return;
      setInvalid(false);
      setDraft(format(props.value));
      const frame = window.requestAnimationFrame(() => {
        if (inputRef && inputRef === document.activeElement) inputRef.select();
      });
      return () => window.cancelAnimationFrame(frame);
    },
  );

  const commitDraft = () => {
    const text = draft().trim().replace(',', '.');
    const parsed = Number(text);
    if (!/^[+-]?(?:\d+(?:\.\d*)?|\.\d+)$/.test(text) || !Number.isFinite(parsed)) {
      setInvalid(true);
      inputRef?.focus();
      return;
    }
    const next = clamp(parsed, props.min, props.max);
    if (next !== props.value) props.onChange(next);
    setOpen(false);
  };

  const stepBy = (direction: 1 | -1) => {
    const delta = step() * multiplier();
    const next = clamp(props.value + direction * delta, props.min, props.max);
    if (next !== props.value) props.onChange(next);
  };

  const formatWithUnit = (num: number) => {
    const raw = format(num);
    if (!props.unit) return raw;
    return props.unit === '%' ? `${raw}%` : `${raw} ${props.unit}`;
  };

  return (
    <>
      <div class="cw-number-group" data-size={props.size ?? 'md'}>
        <Show when={activeMultipliers().length > 1}>
          <button
            type="button"
            class="cw-number-field__mult"
            aria-label={`${props.multiplierLabel ?? props.label} x${multiplier()}`}
            data-active={multiplier() > 1 ? 'true' : undefined}
            title={props.multiplierLabel ?? `${props.label} ×${multiplier()}`}
            disabled={props.disabled}
            onClick={cycleMultiplier}
          >
            x{multiplier()}
          </button>
        </Show>
        <div class="cw-number-field" data-size={props.size ?? 'md'}>
          <button
            type="button"
            class="cw-number-field__btn"
            aria-label={props.decreaseLabel}
            disabled={props.disabled || props.value <= props.min}
            onClick={() => stepBy(-1)}
          >
            −
          </button>
          <button
            type="button"
            class="cw-number-field__value"
            title={props.label}
            aria-label={`${props.label} ${formatWithUnit(props.value)}`}
            aria-haspopup="dialog"
            disabled={props.disabled}
            onClick={() => setOpen(true)}
          >
            <span class="cw-number-field__readout">{format(props.value)}</span>
            <Show when={props.unit}>
              <span class="cw-number-field__unit"> {props.unit}</span>
            </Show>
          </button>
          <button
            type="button"
            class="cw-number-field__btn"
            aria-label={props.increaseLabel}
            disabled={props.disabled || props.value >= props.max}
            onClick={() => stepBy(1)}
          >
            +
          </button>
        </div>
      </div>

      <Show when={open()}>
        <Dialog
          open={open()}
          title={props.label}
          closeLabel={props.closeLabel}
          onClose={() => setOpen(false)}
          footer={
            <>
              <Button variant="secondary" size="sm" onClick={() => setOpen(false)}>
                {props.cancelLabel}
              </Button>
              <Button variant="primary" size="sm" onClick={commitDraft}>
                {props.applyLabel}
              </Button>
            </>
          }
        >
          <form
            class="cw-number-modal"
            onSubmit={(event) => {
              event.preventDefault();
              commitDraft();
            }}
          >
            <div class="cw-number-modal__field">
              <input
                ref={inputRef}
                data-autofocus
                class="cw-number-modal__input"
                type="text"
                inputmode="decimal"
                aria-label={props.label}
                aria-invalid={invalid() ? 'true' : undefined}
                aria-describedby={invalid() ? `${errorId} ${rangeId}` : rangeId}
                value={draft()}
                onInput={(event) => {
                  setDraft(event.currentTarget.value);
                  setInvalid(false);
                }}
              />
              <Show when={props.unit}>
                <span class="cw-number-modal__unit">{props.unit}</span>
              </Show>
            </div>
            <Show when={invalid()}>
              <p id={errorId} class="cw-number-modal__error" role="alert">
                {props.invalidLabel}
              </p>
            </Show>
            <p id={rangeId} class="cw-number-modal__range">
              {formatWithUnit(props.min)} – {formatWithUnit(props.max)}
            </p>
          </form>
        </Dialog>
      </Show>
    </>
  );
}

export const numberFieldMeta = {
  name: 'NumberField',
  status: 'alpha',
  summary: '범위가 있는 수치 설정. −/+ 버튼과 중앙 값 탭 시 직접 입력 팝업을 함께 제공한다.',
  tokens: [
    'number-field.height',
    'number-field.height-sm',
    'number-field.bg',
    'number-field.border.*',
    'number-field.button.*',
    'number-field.value.*',
    'number-field.radius',
    'field.focus-ring',
  ],
} as const;
