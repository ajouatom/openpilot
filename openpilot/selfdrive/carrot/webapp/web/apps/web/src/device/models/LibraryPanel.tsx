import { createSignal, createUniqueId, For, Show } from 'solid-js';
import type { ModelChoice, ModelSnapshot } from '@carrot/protocol';
import { Button, Checkbox, ProgressBar, SelectField } from '@carrot/ui';
import { SystemRow } from '../system-row';
import type { Labels } from './labels';
import { hostLine, hostOnly, installed, lastDrive, picked, resendable } from './library';
import { chosen, description, nameOf, present, size } from './presentation';
import type { ModelSource } from './source';

// Both run the same driving model, on eGPU and Jetson.
const cautioned = ['springbock', 'springbock-noo-v8'];
// The head that Jetson runs with either model, and the start of its weight hash.
const parallax = 'Jetson Parallax V4.2.14 · 9d7d0728e778';

type Props = { data: ModelSnapshot; t: Labels; source: ModelSource };

function Files(props: { choice: ModelChoice; hostOnly: boolean; fresh: boolean; t: Labels }) {
  const local = () => {
    const { downloaded, partial_bytes: partial, size: total } = props.choice;
    if (!downloaded && partial) return props.t.partial + ' ' + size(partial) + (total ? ' / ' + size(total) : '');
    return (total ? size(total) + ' · ' : '') + (downloaded ? props.t.downloaded : props.t.missing);
  };
  return <>
    <Show when={!props.hostOnly && !props.choice.jetson_only}><span>eGPU · {local()}</span></Show>
    <span>Jetson · {!props.fresh ? props.t.unknown : props.choice.jetson_bytes ? size(props.choice.jetson_bytes) : props.t.missing}</span>
  </>;
}

/** How the last confirmed choice went, next to the model it was made for. */
function Feedback(props: { name: string; busy: boolean; t: Labels }) {
  return (
    <div class="device-models__group" role="status" data-task="">
      <span>{props.name} · {props.t.use} · {props.busy ? props.t.running : props.t.done}</span>
      <Show when={props.busy}><ProgressBar ariaLabel={props.t.use} /></Show>
    </div>
  );
}

function External(props: Props) {
  const [local, setLocal] = createSignal(false);
  const [open, setOpen] = createSignal<string>();
  const prefix = createUniqueId();
  const heading = createUniqueId();
  const group = () => props.data.external;
  const visible = () => group().options
    .filter(item => !local() || present(item, props.data.jetson_fresh)).map(item => item.id);
  const status = (id: string) => id === group().current ? props.t.current : id === group().pending ? props.t.pending : undefined;
  // This boot's model and the next one, once each.
  const used = () => [...new Set([group().current, group().pending])];
  const caution = () => used().filter(id => id != null && cautioned.includes(id)).map(id => nameOf(group(), id)).join(', ');
  const task = () => {
    const change = props.source.task();
    return change?.kind === 'external' && (props.source.busy() || props.source.result()?.state === 'saved') ? change.choice : undefined;
  };
  const onlyHost = (id: string) => hostOnly(props.source.library(), id);
  // An eGPU without a Jetlink host cannot run this model at all.
  const useless = (id: string) => onlyHost(id) && !!props.data.gpu?.seen && !props.data.jetlink;
  const chosenAlready = (id: string) => group().pending === id && !resendable(props.source.library(), id);
  const inline = () => task()?.id === open() && visible().includes(open()!);
  return (
    <section class="device-models__group" data-kind="external" aria-labelledby={heading}>
      <strong id={heading}>{props.t.external} · {props.t.current}{' '}
        <span data-boot="current">{nameOf(group(), group().current) ?? props.t.unknown}</span> → {props.t.pending}{' '}
        <span data-boot="pending">{nameOf(group(), group().pending)}</span></strong>
      <p class="cw-supporting-text">{props.t.hint}</p>
      <Show when={props.source.library()}>{library => <>
        <Show when={hostLine(library(), props.t)}>{line => <p data-host>{line()}</p>}</Show>
        <Show when={picked(library(), props.t)}>{line => <p data-pick>{line()}</p>}</Show>
      </>}</Show>
      <p class="cw-supporting-text">{props.t.shared}</p>
      <Show when={caution()}>{names => <>
        <details data-parallax>
          <summary>{parallax} · {props.t.changes}</summary>
          <p>{props.t.summary}</p>
        </details>
        <p role="note" data-caution>{names()} · {props.t.watch}</p>
      </>}</Show>
      <Show when={used().some(id => chosen(group(), id)?.jetson_only)}><p role="note">{props.t.experimental}</p></Show>
      <Checkbox checked={local()} onChange={setLocal} label={props.t.local} />
      <Show when={!inline() && task()}>{choice => <Feedback name={choice().name} busy={props.source.busy()} t={props.t} />}</Show>
      <ul class="system-list" aria-label={props.t.external}>
        <For each={visible()} fallback={<li class="system-row">{props.t.empty}</li>}>{id => {
          const panel = prefix + id;
          return (
            <Show when={chosen(group(), id)}>{choice =>
              <li data-model={id}>
                <SystemRow title={choice().name} detail={description(choice(), onlyHost(id), props.t)} status={status(id)}
                  panel={panel} expanded={open() === id} onClick={() => setOpen(open() === id ? undefined : id)} />
                <Show when={open() === id}>
                  <div id={panel} class="device-models__detail">
                    <Files choice={choice()} hostOnly={onlyHost(id)} fresh={props.data.jetson_fresh} t={props.t} />
                    <Show when={choice().jetson_only}><p>{props.t.experimental}</p></Show>
                    <Button variant="primary" aria-haspopup="dialog"
                      disabled={chosenAlready(id) || useless(id) || !props.source.canSelect() || props.source.busy()}
                      onClick={() => props.source.ask({ kind: 'external', choice: choice(), expected: group().pending })}>{props.t.use}</Button>
                    <Show when={task()?.id === id}><Feedback name={choice().name} busy={props.source.busy()} t={props.t} /></Show>
                  </div>
                </Show>
              </li>
            }</Show>
          );
        }}</For>
      </ul>
      <Show when={props.data.jetlink && !props.data.jetson_fresh}>
        <p class="cw-supporting-text">{props.t.stale}</p>
      </Show>
    </section>
  );
}

function Internal(props: Props) {
  const heading = createUniqueId();
  const group = () => props.data.internal;
  function select(id: string) {
    const choice = chosen(group(), id);
    if (choice && id !== group().pending) void props.source.apply({ kind: 'internal', choice, expected: group().pending });
  }
  return (
    <section class="device-models__group" data-kind="internal" aria-labelledby={heading}>
      <strong id={heading}>{props.t.internal}</strong>
      <SelectField label={props.t.internal} value={group().pending} onChange={select}
        disabled={!props.source.canSelect()}
        options={group().options.map(item => installed(props.source.library(), item.id) ? { value: item.id, label: item.name }
          : { value: item.id, label: item.name + ' (' + props.t.notInstalled + ')', disabled: true })} />
      <p class="cw-supporting-text">{props.t.fallback}</p>
      <Show when={props.source.library()}>{library =>
        <Show when={lastDrive(library(), group().pending, props.t)}>{line => <p data-last>{line()}</p>}</Show>
      }</Show>
      <Show when={props.source.result()?.kind === 'internal' && props.source.result()?.state === 'saved'}>
        <p role="status">{props.t.internalSaved}</p>
      </Show>
    </section>
  );
}

export function LibraryPanel(props: Props) {
  return (
    <div class="device-models__stack">
      <External {...props} />
      <Internal {...props} />
    </div>
  );
}
