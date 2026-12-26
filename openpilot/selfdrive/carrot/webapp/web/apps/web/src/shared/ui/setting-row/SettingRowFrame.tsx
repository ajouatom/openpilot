import { createUniqueId, For, Show } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { IconStar, IconStarFilled } from '@carrot/ui';
import './setting-row.css';

export function SettingRowFrame(props: {
  name: string; kind: string; title: string; lines: string[]; restart?: string; defaultHint?: string;
  favorite?: { selected: boolean; label: string; toggle: () => void };
  links?: { name: string; title: string }[]; linkLabel: string;
  /** Why the last change of this row did not go as shown. */
  problem?: string;
  onOpen: (name: string) => void; children: JSX.Element;
}) {
  const id = createUniqueId();
  const titleId = id + '-title';
  return (
    <div class="setting-row" data-setting={props.name} data-kind={props.kind}>
      <div class="setting-row__body">
        <div class="setting-row__title-bar">
          <Show when={props.favorite}>{favorite =>
            <button type="button" class="setting-row__favorite" id={id + '-favorite'}
              aria-labelledby={id + '-favorite ' + titleId} aria-label={favorite().label}
              aria-pressed={favorite().selected ? 'true' : 'false'} onClick={() => favorite().toggle()}>
              <Show when={favorite().selected} fallback={<IconStar class="setting-row__star-icon" />}>
                <IconStarFilled class="setting-row__star-icon" />
              </Show>
            </button>
          }</Show>
          <button type="button" class="setting-row__main" aria-haspopup="dialog" onClick={() => props.onOpen(props.name)}>
            <span id={titleId} class="setting-row__title">{props.title}</span>
            <Show when={props.restart}><span class="cw-supporting-text">{props.restart}</span></Show>
            <Show when={props.defaultHint}>
              <span class="cw-supporting-text setting-row__default">{props.defaultHint}</span>
            </Show>
            <Show when={props.lines.length}>
              <span class="cw-supporting-text setting-row__desc" data-multiline={props.lines.length > 1 ? 'true' : undefined}>
                <For each={props.lines}>{line => <span class="setting-row__desc-line">{line}</span>}</For>
              </span>
            </Show>
          </button>
        </div>
        <Show when={props.links?.length}>
          <div class="setting-row__detail-links">
            <For each={props.links} keyed={link => link.name}>{link =>
              <button type="button" class="setting-row__detail-link" data-setting={link().name} aria-haspopup="dialog"
                onClick={() => props.onOpen(link().name)}>
                {props.linkLabel} · {link().title}
              </button>
            }</For>
          </div>
        </Show>
      </div>
      <div class="setting-row__control">{props.children}</div>
      <Show when={props.problem}><p class="cw-supporting-text setting-row__problem" role="alert">{props.problem}</p></Show>
    </div>
  );
}
