import { createUniqueId, For, Show } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { IconStar, IconStarFilled } from '@carrot/ui';
import './setting-row.css';

type Target = { name: string; title: string; href?: string };
type Open = { href: string; onOpen?: never } | { href?: never; onOpen: (name: string) => void };

function RowLink(props: {
  target: Target; open?: (name: string) => void; main?: boolean; descriptionId?: string;
  children: JSX.Element;
}) {
  const className = props.main ? 'setting-row__main' : 'setting-row__detail-link';
  return (
    <Show when={props.target.href} fallback={
      <button type="button" class={className} aria-haspopup="dialog"
        aria-describedby={props.descriptionId} onClick={() => props.open?.(props.target.name)}>
        {props.children}
      </button>
    }>
      <a class={className} href={props.target.href} aria-describedby={props.descriptionId}>
        {props.children}
      </a>
    </Show>
  );
}

export function SettingRowFrame(props: Open & {
  name: string; kind: string; title: string; lines: string[]; restart?: string; defaultHint?: string;
  favorite?: { selected: boolean; label: string; disabled?: boolean; toggle: () => void };
  links?: Target[]; linkLabel: string; children: JSX.Element;
}) {
  const id = createUniqueId();
  const titleId = id + '-title';
  const descriptionId = id + '-description';
  return (
    <div class="setting-row" data-setting={props.name} data-kind={props.kind}>
      <div class="setting-row__body">
        <div class="setting-row__title-bar">
          <Show when={props.favorite}>{favorite =>
            <button type="button" class="setting-row__favorite" id={id + '-favorite'}
              aria-labelledby={id + '-favorite ' + titleId} aria-label={favorite().label}
              aria-pressed={favorite().selected ? 'true' : 'false'} disabled={favorite().disabled}
              onClick={() => favorite().toggle()}>
              <Show when={favorite().selected} fallback={<IconStar class="setting-row__star-icon" />}>
                <IconStarFilled class="setting-row__star-icon" />
              </Show>
            </button>
          }</Show>
          <div class="setting-row__copy">
            <RowLink main target={props} open={props.onOpen}
              descriptionId={props.lines.length ? descriptionId : undefined}>
              <span id={titleId} class="setting-row__title">{props.title}</span>
            </RowLink>
            <Show when={props.restart}><span class="cw-supporting-text">{props.restart}</span></Show>
            <Show when={props.defaultHint}>
              <span class="cw-supporting-text setting-row__default">{props.defaultHint}</span>
            </Show>
            <Show when={props.lines.length}>
              <span id={descriptionId} class="cw-supporting-text setting-row__desc"
                data-multiline={props.lines.length > 1 ? 'true' : undefined}>
                <For each={props.lines}>{line => <span class="setting-row__desc-line">{line}</span>}</For>
              </span>
            </Show>
          </div>
        </div>
        <Show when={props.links?.length}>
          <div class="setting-row__detail-links">
            <For each={props.links}>{link =>
              <RowLink target={link} open={props.onOpen}>{props.linkLabel} · {link.title}</RowLink>
            }</For>
          </div>
        </Show>
      </div>
      <div class="setting-row__control">{props.children}</div>
    </div>
  );
}
