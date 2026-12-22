import { createMemo, For, Show } from 'solid-js';
import { Button, IconCheck, IconChevronRight, SearchField, Spinner } from '@carrot/ui';
import type { IntroContext } from '@carrot/device-entry';
import { LOCALES } from '@/shared/i18n/messages';
import { OptionCard } from '@/features/intro/presentation';
import { createVehicleIndex, normalize } from '../../../web/src/shared/lib/vehicle-search';
import { changeDescription, changeTitles } from '../../../web/src/device/backup/presentation';
import { labels as backupCopy } from '../../../web/src/device/backup/labels';
import type { Copy } from './labels';
import type { IntroFlow } from './flow';
import type { IntroPreset } from '@carrot/protocol';

interface Props {
  flow: IntroFlow;
  ctx: IntroContext;
  t: Copy;
}

export function Welcome(props: Props) {
  const { flow, ctx } = props;
  const returning = () => !flow.preview && flow.state()?.should_show === false;
  return (
    <>
      <div class="intro-block">
        <p class="intro-label" id="intro-language">{props.t.language}</p>
        <div class="intro-lang-grid" role="group" aria-labelledby="intro-language">
          <For each={LOCALES}>{item =>
            <button type="button" lang={item.id} aria-pressed={ctx.locale === item.id ? 'true' : 'false'}
              class={ctx.locale === item.id ? 'intro-lang is-active' : 'intro-lang'}
              onClick={() => ctx.changeLanguage(item.id)}>
              <span class="intro-lang__name">{item.name}</span>
              <span class="intro-lang__check" aria-hidden="true"><IconCheck class="cw-icon--sm" /></span>
            </button>
          }</For>
        </div>
      </div>
      <Show when={!flow.preview}>
        <div class="intro-actions intro-vehicle">{ctx.vehicleSummary}</div>
      </Show>
      <div class="intro-actions intro-actions--split">
        <Button class="intro-restore intro-restore-link" variant="ghost" onClick={flow.restore}>{props.t['welcome.restore']}</Button>
        <Button class="intro-next" variant="primary" onClick={flow.next}>
          {returning() ? props.t.again : props.t.start}
        </Button>
      </div>
      <div class="intro-actions intro-actions--split">
        <Show when={flow.writable && !returning()}>
          <Button class="intro-skip" variant="ghost" onClick={flow.skip}>{props.t.skip}</Button>
        </Show>
        <a class="cw-btn cw-btn--ghost" href="/drive">{flow.preview ? props.t['review.previewDone'] : props.t.web}</a>
      </div>
    </>
  );
}

export function CarPicker(props: Props) {
  const { flow, ctx } = props;
  const source = ctx.source;
  const index = createMemo(() => createVehicleIndex(source.snapshot()?.vehicles.filter(v => v.platform) ?? []));
  const term = createMemo(() => normalize(flow.query()));
  const makers = () => !term() && !flow.maker();
  const matches = createMemo(() => makers() ? [] : index().searchVehicles(flow.maker(), term()));
  const ready = () => source.snapshot() && (source.snapshot()?.version || flow.preview);
  let search: HTMLInputElement | undefined;
  function filterMaker(name: string) {
    flow.setMaker(name);
    flow.chooseVehicle(undefined);
    search?.focus();
  }
  return (
    <>
      <Show when={source.status() === 'loading'}>
        <p class="intro-status" role="status"><Spinner size="sm" />{props.t['car.loading']}</p>
      </Show>
      <Show when={source.status() === 'error'}>
        <p role="alert" class="intro-error">{props.t['car.loadFailed']}</p>
        <Button class="intro-retry" onClick={source.retry}>{props.t['car.retry']}</Button>
      </Show>
      <Show when={source.status() === 'unsupported' || (source.status() === 'ready' && !ready())}>
        <p class="intro-error" role="alert">{props.t.unavailable}</p>
      </Show>
      <Show when={ready()}>
        <SearchField value={flow.query()} inputRef={element => { search = element; }}
          ariaLabel={props.t['car.searchLabel']} placeholder={props.t['car.searchLabel']}
          clearLabel={props.t['car.clearSearch']} onInput={value => {
            flow.setQuery(value);
            flow.setMaker('');
            flow.chooseVehicle(undefined);
          }} />
        <div class="intro-car__results">
          <Show when={flow.maker()}>
            <div class="intro-actions intro-actions--split">
              <strong>{flow.maker()}</strong>
              <Button size="sm" variant="ghost" onClick={() => filterMaker('')}>{props.t['car.allMakers']}</Button>
            </div>
          </Show>
          <Show when={makers() && index().makers.length}>
            <ul class="intro-list" aria-label={props.t['car.allMakers']}>
              <For each={index().makers}>{item =>
                <li class="intro-list__item">
                  <button type="button" class="intro-row" data-maker={item.name} onClick={() => filterMaker(item.name)}>
                    <span class="intro-row__title">{item.name}</span>
                    <span class="intro-row__meta">{props.t['car.modelCount'].replace('{n}', item.count.toLocaleString(ctx.locale))}</span>
                    <span class="intro-row__chevron" aria-hidden="true"><IconChevronRight /></span>
                  </button>
                </li>
              }</For>
            </ul>
          </Show>
          <Show when={!index().makers.length || (!makers() && !matches().length)}>
            <p role="status" class="intro-empty">{props.t['car.noResults']}</p>
          </Show>
          <Show when={matches().length}>
            <ul class="intro-list" aria-label={props.t['car.title']}>
              <For each={matches()}>{item => {
                const selected = () => flow.currentVehicle()?.name === item.name;
                return (
                  <li class="intro-list__item">
                    <button type="button" data-vehicle={item.name} onClick={() => flow.chooseVehicle(item)}
                      class={selected() ? 'intro-row is-active' : 'intro-row'} aria-pressed={selected() ? 'true' : 'false'}>
                      <span class="intro-row__title">{item.name}</span>
                      <Show when={selected()}><span class="intro-row__chevron"><IconCheck /></span></Show>
                    </button>
                  </li>
                );
              }}</For>
            </ul>
            <p class="sr-only" role="status">{props.t['car.resultsStatus'].replace('{n}', matches().length.toLocaleString(ctx.locale))}</p>
          </Show>
        </div>
        <Show when={flow.vehicle()}>{car => <p class="intro-note" role="status">
          {flow.currentVehicle() ? car().name : props.t.reselect.replace('{car}', () => car().name)}
        </p>}</Show>
      </Show>
    </>
  );
}

const presets = {
  radar_long: ['control.radarLong', 'control.radarLongDesc'],
  camera_long: ['control.cameraLong', 'control.cameraLongDesc'],
  stock: ['control.stock', 'control.stockDesc'],
} as const satisfies Record<IntroPreset, [keyof Copy, keyof Copy]>;

export function ControlPicker(props: Props) {
  const flow = props.flow;
  const hdaStep = () => flow.step() === 'hda';
  return (
    <>
      <div class="intro-options" role="group" aria-labelledby="intro-heading">
        <Show when={hdaStep()} fallback={
          <For each={Object.keys(presets) as IntroPreset[]}>{id =>
            <OptionCard title={props.t[presets[id][0]]} description={props.t[presets[id][1]]}
              active={flow.preset() === id} pressed={flow.preset() === id} onSelect={() => flow.setPreset(id)} />
          }</For>
        }>
          <For each={[false, true]}>{second =>
            <OptionCard title={props.t[second ? 'hda.hda2' : 'hda.hda1']}
              description={props.t[second ? 'hda.hda2Desc' : 'hda.hda1Desc']}
              active={flow.hda() === second} pressed={flow.hda() === second} onSelect={() => flow.setHda(second)} />
          }</For>
        </Show>
      </div>
      <p class="intro-note">{props.t.check}</p>
    </>
  );
}

export function Review(props: Props) {
  const flow = props.flow;
  const rows = createMemo(() => {
    const backup = flow.backup();
    if (backup) {
      if (!backup.changes.length) return [[props.t.backup, props.t.unchanged]];
      const titles = changeTitles(backup.changes, props.ctx.locale);
      const t = backupCopy[props.ctx.locale];
      return backup.changes.map(row => [
        titles.get(row.key) ?? row.key,
        changeDescription(row, t),
      ]);
    }
    const preset = flow.preset();
    const rows = [[props.t['review.labelCar'], flow.vehicle()?.name]];
    if (flow.vehicle()?.hkg) rows.push([props.t['review.labelHda'], props.t[flow.hda() ? 'hda.hda2' : 'hda.hda1']]);
    if (preset) rows.push([props.t['review.labelControl'], props.t[presets[preset][0]]]);
    return rows;
  });
  return (
    <>
      <dl class="intro-summary">
        <For each={rows()}>{([label, value]) =>
          <div class="intro-summary__row">
            <dt class="intro-summary__label">{label}</dt>
            <dd class="intro-summary__value"><span class="intro-summary__text">{value}</span></dd>
          </div>
        }</For>
      </dl>
      <p class="intro-note">{flow.preview ? props.t['common.preview'] : props.t.review}</p>
    </>
  );
}
