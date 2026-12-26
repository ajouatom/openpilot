import { createMemo, createSignal, onSettled } from 'solid-js';
import type { IntroContext } from '@carrot/device-entry';
import type { BackupChange, BackupRestore, IntroPreset, IntroSetup, IntroState, VehicleOption } from '@carrot/protocol';
import { vehicleMaker } from '../../../../catalog/maker';
import { canApplyIntro, readIntro } from '@carrot/device-entry/intro';
import { applyIntro } from './client';

export type Step = 'welcome' | 'car' | 'hda' | 'control' | 'restore' | 'legal' | 'review' | 'skip' | 'done';
export type RestoreDraft = { request: BackupRestore; changes: BackupChange[] };
type Choice = { name: string; platform: string; version: string; hkg: boolean };
type Receipt = Awaited<ReturnType<typeof applyIntro>>;

export const isPreview = () => new URLSearchParams(location.search).getAll('preview').includes('1');
const stepPath = (step: Step) => step === 'welcome' ? '/intro' : '/intro/' + step;

// The URL contains navigation only. A refresh cannot recover or submit a previous draft.
export function createFlow(ctx: IntroContext) {
  const preview = isPreview();
  const writable = !preview && canApplyIntro(ctx.features);
  const [state, setState] = createSignal<IntroState>();
  const [readError, setReadError] = createSignal(false);
  const [step, setStep] = createSignal<Step>('welcome');
  const [vehicle, setVehicle] = createSignal<Choice>();
  const [query, setQuery] = createSignal('');
  const [maker, setMaker] = createSignal('');
  const [hda, setHda] = createSignal<boolean>();
  const [preset, setPreset] = createSignal<IntroPreset>();
  const [backup, setBackup] = createSignal<RestoreDraft | null>(null);
  const [recompare, setRecompare] = createSignal(false);
  const [accepted, accept] = createSignal(false);
  const [busy, setBusy] = createSignal(false);
  const [receipt, setReceipt] = createSignal<Receipt>();
  const [finished, setFinished] = createSignal(false);
  const [historyFailed, setHistoryFailed] = createSignal(false);
  let posting = false;
  let returning = false;
  let reading: AbortController | undefined;

  // A failed save can change the device's vehicle version. Keep the draft
  // visible, but require an explicit selection against the refreshed list.
  const currentVehicle = createMemo(() => {
    const car = vehicle();
    const source = ctx.source.snapshot();
    if (car && source && car.version === (source.version ?? '')
      && source.vehicles.some(v => v.name === car.name && v.platform === car.platform)) return car;
  });

  const steps = createMemo<Step[]>(() => {
    if (step() === 'skip') return ['welcome', 'skip'];
    if (step() === 'restore' || backup()) return ['welcome', 'restore', 'legal', 'review'];
    const list: Step[] = ['welcome', 'car'];
    if (vehicle()?.hkg) list.push('hda');
    return [...list, 'control', 'legal', 'review'];
  });

  function chooseVehicle(option?: VehicleOption) {
    const version = ctx.source.snapshot()?.version;
    if (!option || option.name !== vehicle()?.name || option.platform !== vehicle()?.platform) {
      setHda(undefined);
      setPreset(undefined);
    }
    accept(false);
    if (!option?.platform || (!version && !preview)) return setVehicle(undefined);
    const { name, platform } = option;
    setVehicle({ name, platform, version: version ?? '', hkg: /^(hyundai|kia|genesis)$/i.test(vehicleMaker(name, platform)) });
  }

  function draft(): IntroSetup | undefined {
    const restore = backup();
    if (restore) return recompare() ? undefined : { kind: 'restore', backup: restore.request };
    const car = currentVehicle();
    const control = preset();
    if (!car || !control || (car.hkg && hda() === undefined)) return;
    return {
      kind: 'new', vehicle: { name: car.name, version: car.version }, preset: control,
      ...(car.hkg ? { hda: hda() } : {}),
    };
  }

  // Only step names are stored in history, never vehicle details or backup data.
  const trail = (): Step[] => history.state?.cwIntro ?? [];
  function route(next: Step, replace = false) {
    const url = stepPath(next) + (preview ? '?preview=1' : '');
    if (location.pathname + location.search !== url) {
      if (replace) history.replaceState(null, '', url);
      else history.pushState({ cwIntro: [...trail(), step()] }, '', url);
    }
    setStep(next);
  }

  function rewind(target: Step) {
    const previous = trail();
    const index = previous.lastIndexOf(target);
    if (index < 0) return route(target, true);
    returning = true;
    history.go(index - previous.length);
  }

  function readRoute() {
    returning = false;
    if (posting || receipt() || finished()) return route(step(), true);
    const path = location.pathname.replace(/\/$/, '');
    let target: Step = 'welcome';
    if (path === '/intro/skip' && writable) target = 'skip';
    else if (path === '/intro/restore' || path === '/intro/car') {
      target = path === '/intro/restore' ? 'restore' : 'car';
      if (target === 'car') setBackup(null);
    } else if (path === '/intro/hda' && currentVehicle()?.hkg && !backup()) target = 'hda';
    else if (path === '/intro/control' && currentVehicle() && !backup() && (!currentVehicle()?.hkg || hda() !== undefined)) target = 'control';
    else if ((path === '/intro/legal' || path === '/intro/review') && draft()) {
      target = path === '/intro/review' && accepted() ? 'review' : 'legal';
    }
    route(target, true);
  }

  function reset() {
    setVehicle(undefined);
    setMaker('');
    setQuery('');
    setPreset(undefined);
    setHda(undefined);
    setBackup(null);
    setRecompare(false);
    accept(false);
    setReceipt(undefined);
  }

  function refresh() {
    reading?.abort();
    setReadError(false);
    setState(undefined);
    if (preview) return;
    const request = reading = new AbortController();
    void readIntro(request.signal).then(data => {
      if (!request.signal.aborted) setState(data);
    }).catch(() => {
      if (!request.signal.aborted) setReadError(true);
    });
  }

  function retry() {
    if (posting || returning) return;
    if (receipt()) {
      setReceipt(undefined);
      accept(false);
      setRecompare(!!backup());
      rewind(step() === 'skip' ? 'welcome' : backup() ? 'restore' : 'car');
    }
    ctx.source.retry();
    refresh();
  }

  onSettled(() => {
    readRoute();
    refresh();
    const resume = (event: PageTransitionEvent) => {
      if (event.persisted && !posting) {
        reset();
        setFinished(false);
        setHistoryFailed(false);
        returning = false;
        route('welcome', true);
        refresh();
      }
    };
    window.addEventListener('popstate', readRoute);
    window.addEventListener('pageshow', resume);
    return () => {
      reading?.abort();
      window.removeEventListener('popstate', readRoute);
      window.removeEventListener('pageshow', resume);
    };
  });

  function canAdvance() {
    switch (step()) {
      case 'welcome': return true;
      case 'car': return !!currentVehicle();
      case 'hda': return hda() !== undefined;
      case 'control': return !!preset();
      case 'restore': return !!backup() && !recompare();
      case 'legal': return !!draft();
      default: return false;
    }
  }

  function next() {
    if (posting || returning || receipt() || !canAdvance()) return;
    if (step() === 'welcome') {
      setBackup(null);
      setRecompare(false);
      accept(false);
      return route('car');
    }
    if (step() === 'legal') accept(true);
    route(steps()[steps().indexOf(step()) + 1]);
  }

  function back() {
    if (!posting && !returning && !receipt()) rewind(steps()[steps().indexOf(step()) - 1] ?? 'welcome');
  }

  async function submit() {
    const revision = state()?.revision;
    if (!writable || isPreview() || !revision || posting || returning || receipt() || finished()) return;
    const setup = step() === 'skip' && state()?.should_show ? { kind: 'skip' } as const
      : step() === 'review' && accepted() ? draft() : undefined;
    if (!setup) return;
    posting = true;
    setBusy(true);
    try {
      const result = await applyIntro(revision, setup);
      if (result.status === 'saved' && result.state?.completed) {
        setState(result.state);
        setFinished(true);
        ctx.saveLanguage();
        if (setup.kind === 'skip') return location.replace('/');
        setHistoryFailed(!!result.result?.history_failed);
        reset();
        route('done', true);
        ctx.source.retry();
      } else {
        setReceipt(result.status === 'saved' ? { status: 'unknown' } : result);
      }
    } catch {
      setReceipt({ status: 'unknown' });
    } finally {
      posting = false;
      setBusy(false);
    }
  }

  return {
    step, steps, state, preview, writable, readError, busy, receipt, historyFailed,
    vehicle, currentVehicle, chooseVehicle, query, setQuery, maker, setMaker, hda, preset, backup, recompare,
    setHda: (value: boolean) => { accept(false); setHda(value); },
    setPreset: (value: IntroPreset) => { accept(false); setPreset(value); },
    setBackup: (value: RestoreDraft | null) => { accept(false); setRecompare(false); setBackup(value); },
    retry, next, back, canAdvance, submit,
    restore: () => { if (!backup()) reset(); route('restore'); },
    skip: () => route('skip'),
  };
}
export type IntroFlow = ReturnType<typeof createFlow>;
