import { createSignal, createUniqueId, For, onSettled, Show } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { Button, Radio, Switch, Toast } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { createToast } from '@/shared/lib/toast';
import { LoadingRows } from '@/shared/ui/loading';
import { changeLegacy, LegacyError, readLegacy } from '../legacy';
import type { EngineSound } from '../sound/engine';
import { labels } from './labels';
import '../../pages/bluetooth/bluetooth.css';
import './styles.css';

/** The answer of carrot-server's bluetooth_http/virtual_shift.rs. */
interface State {
  enabled: boolean; sound: number; output: number; range: number; feel: number;
  tone: Record<typeof tones[number], number>;
  gears: { ratios: number[]; finals: number[] };
  sounds: { id: number; ko: string; en: string; zh: string }[];
  /** The sound that a listen button plays now, or 0. */
  preview: number;
  stationary: boolean;
  car: { address: string; name: string; state: string; error: string };
}
type Picks = Partial<Pick<State, 'enabled' | 'sound' | 'output' | 'range' | 'feel' | 'tone'>>;

const API = '/api/virtual-shift';
const tones = ['pops', 'low', 'rough'] as const;

function Choices(props: {
  title: string; value: number; options: { value: number; label: string }[]; pick: (value: number) => void;
  extra?: (value: number) => JSX.Element;
}) {
  const name = createUniqueId();
  return (
    <fieldset class="shift-choices">
      <legend class="cw-section-title">{props.title}</legend>
      <For each={props.options} keyed={option => option.value}>{option => {
        const { value } = option();
        return (
          <div class="bt-toggle">
            <Radio name={name} value={String(value)} label={option().label}
              checked={props.value === value} onChange={() => props.pick(value)} />
            {props.extra?.(value)}
          </div>
        );
      }}</For>
    </fieldset>
  );
}

/** Virtual gear shift: sound, output, feel, rpm range and gear ratios. */
export function ShiftView(props: { locale: Locale; engine: EngineSound }) {
  const { engine } = props;
  const t = () => labels[props.locale];
  const [state, setState] = createSignal<State>();
  const [phone, setPhone] = createSignal(engine.status());
  // What was touched shows at once. The device's own answer replaces it, so a refused change jumps back.
  const [picks, setPicks] = createSignal<Picks>({});
  // What is typed stays until it is saved or taken back.
  const [typed, setTyped] = createSignal<string[]>();
  const [lost, setLost] = createSignal<unknown>();
  const toast = createToast(8000);
  let connect: HTMLAnchorElement | undefined;
  let waiting = 0;
  let queue = Promise.resolve();

  function explain(problem: unknown) {
    if (!(problem instanceof LegacyError) || problem.kind === 'off') return t().off;
    if (problem.kind === 'refused') return t().refused;
    return problem.message.includes('invalid gears') ? t().gearsBad : problem.message || t().off;
  }

  async function refresh(polled = false) {
    const next = await readLegacy<State>(API);
    if (polled && waiting) return; // older than the change on its way
    setState(next);
    setPhone(engine.status());
    setLost(undefined);
  }

  function run(action?: () => Promise<unknown>, touched: Picks = {}) {
    waiting += 1;
    toast.clear();
    setPicks(before => ({ ...before, ...touched }));
    queue = queue.then(async () => {
      try { await action?.(); } catch (problem) { toast.show(explain(problem)); }
      try { await refresh(); } catch (problem) { setLost(() => problem); }
      waiting -= 1;
      if (!waiting) setPicks({});
    });
  }
  const change = (operation: string, body: object = {}, touched: Picks = {}) =>
    run(() => changeLegacy(API + '/' + operation, body), touched);

  onSettled(() => {
    let timer: number | undefined;
    let closed = false;
    const poll = async () => {
      if (!waiting && !document.hidden) await refresh(true).catch(problem => { setLost(() => problem); });
      if (!closed) timer = window.setTimeout(poll, 1000);
    };
    void poll();
    return () => {
      closed = true;
      window.clearTimeout(timer);
    };
  });

  function pickOutput(output: number) {
    if (output === 1 && !state()?.car.address) { // nothing to play through yet: show where the car is connected
      run(() => Promise.reject(new LegacyError('failed', t().pickFirst)), { output });
      connect?.scrollIntoView({ block: 'center' });
      connect?.focus({ preventScroll: true });
      return;
    }
    engine.play(output === 2); // within the touch: a browser starts no sound later
    change('output', { output }, { output });
  }

  function listen(sound: number, playing: boolean) {
    if (playing) return change('stop');
    if (state()?.output === 2) engine.play(true); // heard where it is pressed
    change('preview', { sound });
  }

  const saveGears = (gears: string) => run(async () => {
    await changeLegacy(API + '/gears', { gears });
    setTyped(undefined);
  });

  function carLine({ address, name, state: link, error }: State['car']) {
    if (!address) return t().carNone;
    // car_audio: a code, then BlueZ's own word
    const [code, ...detail] = error.split(' ');
    const why = Object.hasOwn(t().errors, code) ? t().errors[code as keyof ReturnType<typeof t>['errors']] : undefined;
    return [
      name || address,
      link === 'connected' || link === 'playing' ? t().connected : link === 'connecting' ? t().connecting : t().offline,
      why && detail.length ? `${why} (${detail.join(' ')})` : why || error,
    ].filter(Boolean).join(' · ');
  }

  const phoneLine = () => {
    const { on, running, delay } = phone();
    if (!on) return t().phoneOther;
    if (!running) return t().phoneTouch;
    return [delay && t().phoneDelay(delay), t().phoneHow].filter(Boolean).join(' ');
  };

  return (
    <div class="bt-page bt-stack shift-page">
      <Show when={lost()}>{problem => <p role="alert">{explain(problem())}</p>}</Show>
      <Show when={state()} fallback={<Show when={!lost()}><LoadingRows label={t().loading} /></Show>}>{data => {
        const now = () => ({ ...data(), ...picks() });
        const stored = () => [...data().gears.ratios, ...data().gears.finals].map(String);
        const fields = () => typed() ?? stored();
        const type = (index: number, text: string) => setTyped(fields().map((old, i) => i === index ? text : old));
        const soundName = (id: number) => {
          const sound = data().sounds.find(sound => sound.id === id);
          return sound ? sound[props.locale === 'zh-Hans' ? 'zh' : props.locale] : t().none;
        };
        return <>
          <section class="bt-panel bt-stack" data-shift="switch">
            <div class="bt-toggle">
              <h2 class="cw-section-title">{t().title}</h2>
              <Switch label={t().title} checked={now().enabled} onChange={enabled => change('enable', { enabled }, { enabled })} />
            </div>
            <p class="cw-supporting-text">{t().how}</p>
            <p class="cw-supporting-text shift-caution">{t().caution}</p>
          </section>
          <div class="bt-layout">
            <div class="bt-stack">
              <section class="bt-panel bt-stack" data-shift="feel">
                <Choices title={t().feel} value={now().feel} pick={feel => change('feel', { feel }, { feel })}
                  options={t().feels.map((label, index) => ({ value: index + 1, label }))} />
                <p class="cw-supporting-text">{t().feelHow}</p>
              </section>
              <section class="bt-panel bt-stack" data-shift="range">
                <Choices title={t().range} value={now().range} pick={range => change('range', { range }, { range })}
                  options={t().ranges.map((label, value) => ({ value, label }))} />
                <p class="cw-supporting-text">{t().rangeHow}</p>
              </section>
              <section class="bt-panel bt-stack" data-shift="gears" aria-labelledby="shift-gears">
                <h2 class="cw-section-title" id="shift-gears">{t().gears}</h2>
                <div class="shift-gears">
                  <For each={fields()} keyed={false}>{(value, index) =>
                    <label class="cw-manual-field">
                      {index < 8 ? t().gear(index + 1) : t().finals[index - 8]}
                      <input type="text" inputmode="decimal" autocomplete="off" value={value()}
                        onInput={event => type(index, event.currentTarget.value)} />
                    </label>
                  }</For>
                </div>
                <p class="cw-supporting-text">{t().gearsHow}</p>
                <div class="bt-actions">
                  <Button size="sm" variant="primary"
                    onClick={() => saveGears(fields().map(text => text.trim().replace(',', '.') || '0').join(','))}>{t().save}</Button>
                  <Button size="sm" onClick={() => saveGears('')}>{t().standard}</Button>
                </div>
              </section>
            </div>
            <div class="bt-stack">
              <section class="bt-panel bt-stack" data-shift="sound">
                <Choices title={t().sound} value={now().sound} pick={sound => change('sound', { sound }, { sound })}
                  options={[...data().sounds.map(sound => sound.id), 0].map(id => ({ value: id, label: soundName(id) }))}
                  extra={id => {
                    const playing = () => data().preview === id;
                    const label = () => playing() ? t().stop : t().listen;
                    return id > 0 && <Button size="sm" disabled={!playing() && !data().stationary} aria-label={label() + ': ' + soundName(id)}
                      onClick={() => listen(id, playing())}>{(playing() ? '■ ' : '▶ ') + label()}</Button>;
                  }} />
                <Show when={!data().stationary}><p class="cw-supporting-text">{t().parked}</p></Show>
                <For each={tones}>{key =>
                  <label class="shift-tone">
                    <span class="cw-section-label">{t()[key]}</span>
                    <input type="range" min="0" max="100" step="5" value={now().tone[key]}
                      onInput={event => {
                        const tone = { ...now().tone, [key]: event.currentTarget.valueAsNumber };
                        setPicks(before => ({ ...before, tone }));
                      }}
                      onChange={event => {
                        const tone = { ...now().tone, [key]: event.currentTarget.valueAsNumber };
                        change('tone', tone, { tone });
                      }} />
                    <output>{now().tone[key]}</output>
                  </label>
                }</For>
                <p class="cw-supporting-text">{t().toneHow}</p>
              </section>
              <section class="bt-panel bt-stack" data-shift="output">
                <Choices title={t().output} value={now().output} pick={pickOutput}
                  options={t().outputs.map((label, value) => ({ value, label }))} />
                <Show when={data().output === 2}>
                  <p role="status" class="cw-supporting-text">{phoneLine()}</p>
                  <Show when={!phone().on}>
                    <div class="bt-actions">
                      <Button size="sm" onClick={() => { engine.play(true); run(); }}>{t().phoneHere}</Button>
                    </div>
                  </Show>
                </Show>
              </section>
              <section class="bt-panel bt-stack" data-shift="car" aria-labelledby="shift-car">
                <h2 class="cw-section-title" id="shift-car">{t().car}</h2>
                <p role="status">{carLine(data().car)}</p>
                <div class="bt-actions">
                  <a ref={connect} class="cw-btn cw-btn--secondary cw-btn--sm" href="/system/diagnostics/bluetooth?mode=car">{t().connect}</a>
                  <Show when={data().car.address}>
                    <Button size="sm" onClick={() => run(() => changeLegacy('/api/bluetooth/car-forget'))}>{t().unuse}</Button>
                  </Show>
                </div>
              </section>
            </div>
          </div>
        </>;
      }}</Show>
      <Toast message={toast.message()} />
    </div>
  );
}
