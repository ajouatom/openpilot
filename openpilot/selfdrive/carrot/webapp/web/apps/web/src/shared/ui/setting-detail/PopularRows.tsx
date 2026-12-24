import { For, Show, createMemo } from 'solid-js';
import { ProgressBar } from '@carrot/ui';
import './popular-rows.css';

type PopularValue = string | number;

export interface PopularRowsProps {
  rows: readonly { value: PopularValue; count: number }[];
  current?: PopularValue;
  currentLabel: string;
  formatValue: (value: PopularValue) => string;
  formatCount: (count: number) => string;
  onSelect?: (value: PopularValue) => void;
}

export function PopularRows(props: PopularRowsProps) {
  const most = createMemo(() => Math.max(1, ...props.rows.map(row => row.count)));

  return (
    <div class="setting-popular-rows">
      <For each={props.rows}>
        {(bucket) => {
          const active = () => props.current !== undefined && String(bucket.value) === String(props.current);
          const valueLabel = () => props.formatValue(bucket.value);
          const countLabel = () => props.formatCount(bucket.count);
          const content = () => (
            <>
              <span class="setting-popular-row__main">
                <span class="setting-popular-row__top">
                  <span class="setting-popular-row__value">{valueLabel()}</span>
                  <Show when={active()}>
                    <span class="setting-popular-row__active">{props.currentLabel}</span>
                  </Show>
                </span>
                <ProgressBar value={bucket.count} max={most()} ariaLabel={`${valueLabel()} · ${countLabel()}`} />
              </span>
              <span class="setting-popular-row__count">{countLabel()}</span>
            </>
          );
          return (
            <Show
              when={Boolean(props.onSelect)}
              fallback={<div class="setting-popular-row" data-active={active() ? 'true' : undefined}>{content()}</div>}
            >
              <button
                type="button"
                class="setting-popular-row"
                data-active={active() ? 'true' : undefined}
                onClick={() => props.onSelect?.(bucket.value)}
              >
                {content()}
              </button>
            </Show>
          );
        }}
      </For>
    </div>
  );
}
