import { createEffect, createMemo, createSignal, For, Show, untrack } from 'solid-js';
import { Button, Checkbox, Dialog, IconButton, IconExpand, IconReset, NumberField, ProgressBar, SegmentedControl, SelectField } from '@carrot/ui';
import {
  areas, defaults, diagnostics, saveAreas, saveVision, vision, type Areas, type Point,
} from '@/entities/model-library';
import { t } from '@/shared/i18n';

import { SystemActionRow } from './SystemLinkRow';

const sides = ['left', 'right'] as const;
type Side = typeof sides[number];
const clamp = (v:number, max:number) => Math.max(0, Math.min(max, Math.round(v)));

const directions = [
  { label: 'mlUp', icon: '↑', x: 0, y: -1 },
  { label: 'mlDown', icon: '↓', x: 0, y: 1 },
  { label: 'mlLeft', icon: '←', x: -1, y: 0 },
  { label: 'mlRight', icon: '→', x: 1, y: 0 },
] as const;

function samePoints(a: Point[], b: Point[]) {
  return a === b || (a.length === b.length && a.every(([x, y], i) => x === b[i][0] && y === b[i][1]));
}

function recognition(kind: 'lane' | 'bsd', side: Side) {
  const data = diagnostics()[kind];
  if (data[side] < data.threshold) return t('mlClear');
  return t(kind === 'bsd' ? 'mlDetected' : side === 'left' ? 'mlSolid' : 'mlDashed');
}

function VisionSettings(props: { kind: 'lane' | 'bsd'; open: boolean; close: () => void }) {
  const bsd = props.kind === 'bsd';
  const [draft, setDraft] = createSignal(untrack(vision));
  const label = () => t(bsd ? 'mlBsd' : 'mlLane');
  const data = () => diagnostics()[props.kind];
  const field = (key:'interval'|'smoothing'|'threshold', name:string, min:number, max:number, step:number) => {
    const title = () => label() + ' · ' + name;
    return <div class="system-action-group">
      <span>{name}</span>
      <NumberField label={title()} unit={key === 'threshold' ? '%' : 'ms'} min={min} max={max} step={step}
        value={key === 'smoothing' ? draft().bsd.smoothing : draft()[props.kind][key]}
        decreaseLabel={t('settingsDecrease',{title:title()})} increaseLabel={t('settingsIncrease',{title:title()})}
        cancelLabel={t('cancel')} closeLabel={t('close')} applyLabel={t('settingsProfilesApply')} invalidLabel={t('numberInvalid')}
        onChange={value => {
          setDraft(d => ({...d,[props.kind]:{...d[props.kind],[key]:value}}));
        }}/>
    </div>;
  };
  return <Dialog open={props.open} title={t(bsd ? 'mlBsdSettings' : 'mlLaneSettings')}
    closeLabel={t('close')} onClose={() => {
      setDraft(vision());
      props.close();
    }}
    footer={<Button variant="primary" onClick={() => {
      saveVision(v => bsd ? {...v,bsd:draft().bsd,enabled:draft().enabled} : {...v,lane:draft().lane});
      props.close();
    }}>{t('settingsProfilesApply')}</Button>}>
    <div class="system-action-group">
      <span class="cw-supporting-text">{t(bsd ? 'mlWide' : 'mlRoad')} · {t('mlCount')} {data().count} · {data().fps.toFixed(1)} fps · {data().latencyMs} ms</span>
      <Show when={bsd} fallback={<span>{t('mlCandidates')} {diagnostics().lane.candidates}</span>}>
        <Checkbox checked={draft().enabled} label={label()} onChange={enabled => {setDraft(d => ({...d,enabled}));}}/>
        <span>{t('mlGate')} · {t(vision().enabled ? 'mlActive' : 'mlOff')}</span>
      </Show>
      <Show when={!bsd || vision().enabled}>
        <For each={sides}>{side => {
          const name = () => t(side === 'left' ? 'mlLeft' : 'mlRight');
          return <div class="system-action-group">
            <span>{name()} · {recognition(props.kind, side)} · {data()[side]}%</span>
            <ProgressBar value={data()[side]} ariaLabel={label() + ' ' + name()} />
          </div>;
        }}</For>
      </Show>
      {field('threshold',t('mlConfidence'),0,100,1)}
      {field('interval',t('mlInterval'),50,bsd ? 1000 : 2000,50)}
      <Show when={bsd}>{field('smoothing',t('mlSmoothing'),100,500,100)}</Show>
    </div>
  </Dialog>;
}

type VisionTask = 'lane' | 'bsd' | 'edit' | 'zoom' | 'raw';

export function VisionPanel() {
  const [task,setTask] = createSignal<VisionTask | null>(null);
  const [manual,setManual] = createSignal(false);
  let output!: HTMLTextAreaElement;
  const [draft,setDraft] = createSignal(untrack(areas));
  const [side,setSide] = createSignal<Side>('left');
  const [index,setIndex] = createSignal(0);
  const [step,setStep] = createSignal(5);
  const [history,setHistory] = createSignal<Areas[]>([]);
  const [road,setRoad] = createSignal(false);
  const [frame,setFrame] = createSignal({wide:1,road:1});
  const [offline,setOffline] = createSignal(false);
  const [reset,setReset] = createSignal(false);
  let editor!: HTMLDivElement;
  // The confirmation replaces its trigger inside the same open dialog.
  createEffect(() => reset(), confirming => {
    if (untrack(task) !== 'edit') return;
    const dialog = editor.closest('dialog');
    dialog?.querySelector<HTMLButtonElement>(confirming ? '.vision-cancel-reset' : '.vision-reset')?.focus();
  });
  const points = () => draft()[side()];
  const selected = () => points()[index()];
  const dirty = createMemo(() => sides.some(s => !samePoints(draft()[s], areas()[s])));
  const valid = () => sides.every(s => draft()[s].length >= 3);
  const camera = () => t(road() ? 'mlRoad' : 'mlWide');
  const stream = () => road() ? 'road' : 'wide';
  const remember = () => setHistory(h => [...h.slice(-39),draft()]);
  function change(list:Point[], target:Side=side(), record=true) {
    const previous = draft()[target];
    if (samePoints(list, previous)) return;
    if(record) remember();
    setDraft(old => ({...old,[target]:list}));
  }
  function add(point:Point) {
    setIndex(points().length);
    change([...points(),point]);
  }
  function move(x:number,y:number) {
    if(!selected()) return;
    change(points().map((p,i) => i === index() ? [clamp(p[0]+x*step(),640),clamp(p[1]+y*step(),320)] : p));
  }
  function position(event:PointerEvent) {
    const rect = (event.currentTarget as SVGSVGElement).getBoundingClientRect();
    return [clamp((event.clientX-rect.left)*640/rect.width,640),clamp((event.clientY-rect.top)*320/rect.height,320)] as Point;
  }
  let drag: {id:number; side:Side; index:number; initial:Areas} | undefined;
  const close = () => {
    drag = undefined;
    if (task() === 'edit') editor.closest('.cw-dialog__body')?.scrollTo(0, 0);
    setTask(null);
    setReset(false);
    setManual(false);
  };
  const scene = (interactive:boolean) => <svg viewBox="0 0 640 320" role="img" aria-label={interactive ? t('mlArea') : camera()}
    class="vision-scene" data-edit={interactive ? 'true' : undefined}
    onPointerDown={event => {
      if(!interactive || event.button !== 0 || !event.isPrimary) return;
      const point = position(event);
      // Small viewports can put multiple handles inside a single touch target.
      let nearest = 22 * 640 / event.currentTarget.getBoundingClientRect().width;
      let hit: { side: Side; index: number } | undefined;
      for (const s of [side(), side() === 'left' ? 'right' : 'left'] as Side[]) {
        for (const [i, [x, y]] of draft()[s].entries()) {
          const distance = Math.hypot(x - point[0], y - point[1]);
          if (distance >= nearest) continue;
          nearest = distance;
          hit = { side: s, index: i };
        }
      }
      if (!hit) return add(point);
      setSide(hit.side);
      setIndex(hit.index);
      event.currentTarget.setPointerCapture(event.pointerId);
      drag = { ...hit, id: event.pointerId, initial: draft() };
    }}
    onPointerMove={event => {
      if(!interactive || !drag || event.pointerId !== drag.id) return;
      const target = drag;
      const point = position(event);
      change(draft()[target.side].map((p,i) => target.index === i ? point : p),target.side,draft() === target.initial);
    }}
    onLostPointerCapture={() => {drag=undefined;}}>
    <rect width="640" height="320" fill="var(--cw-bg-hover)" />
    <path d="M0 116 L110 64 240 108 394 71 640 119 V320 H0Z" fill="var(--cw-fg-subtle)" opacity=".35" />
    <path d="M0 320 L285 120 H355 L640 320 Z" fill="var(--cw-bg-canvas)" />
    <g stroke="currentColor" stroke-width="5" fill="none">
      <path d="M28 320 L285 120 M612 320 L355 120"/>
      <path d="M164 320 L303 120 M476 320 L337 120" stroke-dasharray="22 12" stroke-dashoffset={frame()[interactive ? 'wide' : stream()] * 8}/>
    </g>
    <Show when={interactive || !road()}>
      <For each={sides}>{s => <>
        <polygon points={(interactive ? draft() : areas())[s].map(p => p.join(',')).join(' ')} fill-opacity=".3" stroke-width="4"
          fill={interactive && side() === s ? 'var(--cw-accent-bg-default)' : 'currentColor'} stroke="currentColor" />
        <Show when={interactive}><For each={draft()[s]}>{(p,i) =>
          <rect x={p[0]-8} y={p[1]-8} width="16" height="16" stroke="currentColor" stroke-width="3"
            fill={side() === s && i() === index() ? 'var(--cw-accent-bg-default)' : 'var(--cw-bg-canvas)'} />
        }</For></Show>
      </>}</For>
    </Show>
  </svg>;

  return <div class="system-action-group vision-workspace">
    <div class="vision-results">
      <For each={['lane','bsd'] as const}>{kind => <div>
        <strong>{t(kind === 'lane' ? 'mlLane' : 'mlBsd')}</strong>
        <Show when={kind === 'lane' || vision().enabled} fallback={<span>{t('mlOff')}</span>}>
          <For each={sides}>{side => <span class="cw-supporting-text">
            {t(side === 'left' ? 'mlLeft' : 'mlRight')} · {recognition(kind,side)}
          </span>}</For>
        </Show>
      </div>}</For>
    </div>
    <div class="system-action-group vision-preview">
      <div class="vision-camera">
        <SegmentedControl size="sm" appearance="inset" ariaLabel={t('mlCamera')} value={stream()}
          options={[{value:'wide',label:t('mlWideShort')},{value:'road',label:t('mlRoadShort')}]}
          onChange={value => setRoad(value === 'road')} />
        <IconButton label={t('mlRefresh')} disabled={offline()}
          onClick={() => setFrame(f => ({...f,[stream()]:f[stream()]+1}))}>
          <IconReset class="cw-icon" aria-hidden="true" />
        </IconButton>
        <IconButton label={t('mlSnapshot')} onClick={() => setTask('zoom')}>
          <IconExpand class="cw-icon" aria-hidden="true" />
        </IconButton>
      </div>
      {scene(false)}
      <Show when={offline()}><span role="alert">{t('mlOffline')}</span></Show>
    </div>
    <ul class="system-list">
      <SystemActionRow title={t('mlLaneSettings')} onClick={() => setTask('lane')} />
      <SystemActionRow title={t('mlBsdSettings')} onClick={() => setTask('bsd')} />
      <SystemActionRow title={t('mlAdjust')} onClick={() => setTask('edit')}
        status={dirty() ? t('settingsProfilesUnsaved') : undefined} />
      <SystemActionRow title={t('mlRaw')} onClick={() => setTask('raw')} />
    </ul>
    <VisionSettings kind="lane" open={task() === 'lane'} close={close}/>
    <VisionSettings kind="bsd" open={task() === 'bsd'} close={close}/>
    <Dialog open={task() === 'zoom'} title={camera() + ' · #' + frame()[stream()]} wide closeLabel={t('close')} onClose={close}>
      {scene(false)}
    </Dialog>
    <Dialog open={task() === 'edit'} title={t(reset() ? 'mlReset' : 'mlAdjust')} wide closeLabel={t('close')} onClose={close}
      footer={<Show when={reset()} fallback={<>
        <Button disabled={!history().length} onClick={() => {
          setDraft(history()[history().length-1]);setHistory(h => h.slice(0,-1));setIndex(0);
        }}>{t('mlUndo')}</Button>
        <Button variant="primary" disabled={!valid() || offline() || !dirty()} onClick={() => {
          saveAreas(draft());close();
        }}>{t('save')}</Button>
      </>}>
        <Button class="vision-cancel-reset" onClick={() => setReset(false)}>{t('cancel')}</Button>
        <Button variant="primary" disabled={offline()} onClick={() => {
          setDraft(defaults);saveAreas(defaults);setHistory([]);setIndex(0);close();
        }}>{t('mlReset')}</Button>
      </Show>}>
      <div ref={editor} class="system-action-group">
        <Show when={!reset()} fallback={<p>{t('mlResetConfirm')}</p>}>
          {scene(true)}
          <p class="cw-supporting-text">{t('mlHint')}</p>
          <SegmentedControl ariaLabel={t('mlArea')} size="sm" value={side()}
            options={sides.map(s => ({value:s,label:t(s === 'left' ? 'mlLeft' : 'mlRight') + ' (' + draft()[s].length + ')'}))}
            onChange={value => {setSide(value === 'left' ? 'left' : 'right');setIndex(0);}} />
          <div class="vision-point">
            <Show when={points().length > 0}>
              <SelectField label={t('mlPoint')} value={String(index())} onChange={v => setIndex(Number(v))}
                options={points().map((p,i) => ({label:(i+1)+' · '+p.join(', '),value:String(i)}))} />
            </Show>
            <Button size="sm" variant="ghost" onClick={() => setStep(step() === 1 ? 5 : step() === 5 ? 10 : 1)}>{t('mlStep')} {step()} px</Button>
          </div>
          <div class="vision-directions">
            <For each={directions}>{direction =>
              <Button size="sm" disabled={!selected()} aria-label={t(direction.label)}
                onClick={() => move(direction.x, direction.y)}>{direction.icon}</Button>
            }</For>
          </div>
          <div class="vision-point-actions">
            <Button size="sm" onClick={() => add([side() === 'left' ? 160 : 480,220])}>{t('mlAdd')}</Button>
            <Button size="sm" disabled={!selected()} onClick={() => {change(points().filter((_,i) => i !== index()));setIndex(0);}}>{t('mlRemove')}</Button>
            <Button size="sm" variant="ghost" disabled={!selected()} onClick={() => change(points().map(p => [640-p[0],p[1]]),side() === 'left' ? 'right' : 'left')}>{t('mlMirror')}</Button>
            <Button size="sm" variant="ghost" disabled={!selected()} onClick={() => {change([]);setIndex(0);}}>{t('clear')}</Button>
          </div>
          <Button class="vision-reset" size="sm" variant="ghost" disabled={offline()} onClick={() => setReset(true)}>{t('mlReset')}</Button>
          <Show when={offline()}><span role="alert">{t('mlOffline')}</span></Show>
          <Show when={dirty()}>
            <span role="status">{valid() ? t('settingsProfilesUnsaved') : t('mlMinimum')}</span>
          </Show>
        </Show>
      </div>
    </Dialog>
    <Dialog open={task() === 'raw'} title={t('mlRaw')} closeLabel={t('close')} onClose={close}
      footer={<Button onClick={() => {
        output.select();
        try {setManual(!document.execCommand('copy'));} catch {setManual(true);}
      }}>{t('mlCopy')}</Button>}>
      <div class="cw-manual-field">
        <textarea aria-label={t('mlRaw')} ref={output} readonly rows={10} value={JSON.stringify(diagnostics(),null,2)} />
        <Show when={manual()}><span role="status">{t('mlManual')}</span></Show>
        <Checkbox label={t('mlCameraFailure')} checked={offline()} onChange={setOffline} />
      </div>
    </Dialog>
  </div>;
}
