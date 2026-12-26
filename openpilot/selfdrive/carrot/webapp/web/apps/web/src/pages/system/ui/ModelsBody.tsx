import { For, Show, createMemo, createSignal, onCleanup } from 'solid-js';
import { useLocation, useNavigate } from '@solidjs/router';
import { Button, Checkbox, Dialog, ProgressBar, SelectField, TabPanel, Tabs } from '@carrot/ui';
import {
  cache, current, failureReport, gpuState, gpuStates, internal, models, nextInternal, nextModel,
  selectInternal, selectModel, setGpuState, updateCache, type GpuState, type Model,
} from '@/entities/model-library';
import { t } from '@/shared/i18n';
import { SystemDisclosureButton } from './SystemLinkRow';
import { VisionPanel } from './VisionPanel';
import './models.css';

type Operation = 'mlSwitch' | 'mlDownload' | 'mlValidate' | 'mlDelete' | 'mlCompile' | 'mlRetry' | 'mlRestart';
type Job = { action: Operation; model: Model };
const experimental = (model: Model) => model.id === 'springbock-noo-v8';
const locked = (model: Model) => model === current || model === nextModel();
const mb = (bytes: number) => (bytes / 1e6).toFixed(1) + ' MB';

export function ModelsBody() {
  const location = useLocation();
  const navigate = useNavigate();
  const panel = () => location.query.panel === 'gpu' ? 'gpu' : location.query.panel === 'onnx' ? 'onnx' : 'library';
  const [local, setLocal] = createSignal(false);
  const [detail, setDetail] = createSignal<Model | null>(null);
  const [confirm, setConfirm] = createSignal<Job | null>(null);
  const [job, setJob] = createSignal<Job | null>(null);
  const [progress, setProgress] = createSignal(0);
  const [fail, setFail] = createSignal(false);
  const [error, setError] = createSignal(false);
  const [reportError, setReportError] = createSignal(false);
  const busy = () => !!job() && progress() < 100 && !error();
  const visible = createMemo(() => local() ? models.filter(model => cache()[model.id]) : models);
  let timer: number | undefined;
  onCleanup(() => window.clearInterval(timer));

  function run(task: Job) {
    if (busy()) return;
    setConfirm(null);
    setJob(task);
    setError(false);
    setProgress(0);
    const {action, model} = task;
    const simulateFailure = fail();
    setFail(false);
    let pct = 0;
    timer = window.setInterval(() => {
      pct += 20;
      setProgress(pct);
      if (pct === 60 && simulateFailure) {
        window.clearInterval(timer);
        setError(true);
        return;
      }
      if (pct < 100) return;
      window.clearInterval(timer);
      if (action === 'mlSwitch') selectModel(model);
      else if (action === 'mlRetry') setGpuState('mlReady');
      else if (action === 'mlRestart') setGpuState('mlActive');
      else {
        updateCache(old => ({...old, [model.id]: action === 'mlDelete' ? undefined :
          action === 'mlCompile' ? 'mlCompiled' : action === 'mlDownload' ? 'mlReady' :
          old[model.id] === 'mlCompiled' ? 'mlCompiled' : 'mlVerified'}));
        if (action === 'mlCompile' && model === current) setGpuState('mlActive');
      }
    }, 160);
  }

  function exportReport() {
    setReportError(false);
    try {
      const file = document.createElement('a');
      file.href = URL.createObjectURL(new Blob([JSON.stringify(failureReport(), null, 2)], {type:'application/json'}));
      window.setTimeout(() => URL.revokeObjectURL(file.href), 1000);
      file.download = 'egpu-diagnostics-simulated.json';
      file.click();
    } catch { setReportError(true); }
  }

  const feedback = () => <Show keyed when={job()}>{task =>
    <div class="system-action-group" role="status">
      <span>{task.model.name} · {t(task.action)} · {error() ? t('mlFailed') : busy() ? progress() + '%' : t('mlDone')}</span>
      <Show when={busy()}><ProgressBar ariaLabel={t(task.action)} value={progress()} /></Show>
      <Show when={error()}><Button onClick={() => run(task)}>{t('retry')}</Button></Show>
    </div>
  }</Show>;

  const inlineFeedback = () => {
    const model = detail();
    return model && model === job()?.model && visible().includes(model);
  };

  const modelDetail = (model: Model) => {
    const state = cache()[model.id];
    return t(model.noo ? 'mlNoo' : 'mlNoNav') + ' · ' + mb(model.download_bytes) + (state ? ' · ' + t(state) : '');
  };

  const row = (model: Model) => <li>
    <SystemDisclosureButton
      title={model.name}
      detail={modelDetail(model)}
      status={model === current ? t('mlCurrent') : model === nextModel() ? t('mlNext') : undefined}
      expanded={detail() === model}
      panelId={'model-detail-' + model.id}
      onToggle={() => setDetail(detail() === model ? null : model)}
    />
    <Show when={detail() === model}>
      <div id={'model-detail-' + model.id} class="system-report system-diagnostic-result">
        <span>eGPU · {mb(model.download_bytes)} · SHA-256 {model.sha256}</span>
        <span>Jetson · {mb(model.jetson_size)} · SHA-256 {model.jetson_sha256}</span>
        <Show when={experimental(model)}><p>{t('mlWarning')}</p></Show>
        <Button variant="primary" disabled={busy() || nextModel() === model}
          aria-haspopup="dialog" onClick={() => setConfirm({model, action:'mlSwitch'})}>{t('mlSwitch')}</Button>
        <strong>{t('mlCache')}</strong>
        <div class="system-actions">
          <Show when={cache()[model.id]} fallback={<Button disabled={busy()} onClick={() => run({model,action:'mlDownload'})}>{t('mlDownload')}</Button>}>
            <Button disabled={busy()} onClick={() => run({model,action:'mlValidate'})}>{t('mlValidate')}</Button>
            <Button disabled={busy() || cache()[model.id] === 'mlReady' || (model === current && !['mlReady','mlActive','mlEngaged'].includes(gpuState()))}
              aria-haspopup="dialog" onClick={() => setConfirm({model,action:'mlCompile'})}>{t('mlCompile')}</Button>
            <Button disabled={busy() || locked(model)} variant="danger" aria-haspopup="dialog" onClick={() => setConfirm({model,action:'mlDelete'})}>{t('mlDelete')}</Button>
          </Show>
        </div>
        <Show when={job()?.model === model}>{feedback()}</Show>
        <Show when={locked(model)}><span class="cw-supporting-text">{t('mlProtected')}</span></Show>
        <Checkbox label={t('mlFailure')} checked={fail()} onChange={setFail} disabled={busy()} />
      </div>
    </Show>
  </li>;

  return <>
    <Tabs idPrefix="models" class="models-tabs" ariaLabel={t('mlTabs')} value={panel()}
      items={[{value:'library',label:t('mlModels')},{value:'gpu',label:'eGPU'},{value:'onnx',label:'ONNX'}]}
      onChange={id => navigate('/system/models?panel=' + id)} />
    <p class="cw-supporting-text">{t(panel() === 'onnx' ? 'mlVisionDemo' : 'mlDemo')}</p>
    <TabPanel idPrefix="models" class="models-panel" value="library" active={panel() === 'library'}>
      <Show when={panel() === 'library'}>
        <div class="system-action-group">
          <strong>{t('mlExternal')} · {t('mlCurrent')} {current.name} → {t('mlNext')} {nextModel().name}</strong>
          <p class="cw-supporting-text">{t('mlRestartHint')}</p>
          <Show when={experimental(nextModel())}><p>{t('mlWarning')}</p></Show>
          <Checkbox checked={local()} onChange={setLocal} label={t('mlLocal')} />
          <Show when={!inlineFeedback()}>{feedback()}</Show>
          <ul class="system-list">
            <For each={visible()} fallback={<li>{t('mlEmpty')}</li>}>{row}</For>
          </ul>
          <strong>{t('mlInternal')} · {t('mlCurrent')} {internal[0]}</strong>
          <SelectField label={t('mlInternal')} value={nextInternal()} onChange={selectInternal}
            options={internal.map(value => ({value,label:value === 'K-model Nav' ? value + ' · ' + t('mlNoo') : value}))} />
          <p class="cw-supporting-text">{t('mlFallback')}</p>
          <Show when={gpuState() === 'mlFallbackError'}><p>{t('mlFallbackError')}</p></Show>
          <Show when={nextInternal() !== internal[0]}><p role="status">{t('mlSaved')} · {t('mlNext')} {nextInternal()}</p></Show>
        </div>
      </Show>
    </TabPanel>
    <TabPanel idPrefix="models" class="models-panel" value="gpu" active={panel() === 'gpu'}>
      <Show when={panel() === 'gpu'}>
        <div class="system-action-group">
          <strong>eGPU · {current.name} · {mb(current.download_bytes)}</strong>
          <p>JetLink · Jetson · {mb(current.jetson_size)}</p>
          <span>{t('mlMode')}</span>
          <SelectField label={t('mlMode')} value={gpuState()} disabled={busy()}
            options={gpuStates.map(value => ({value,label:t(value === 'mlRejected' ? 'mlBlocked' : value)}))}
            onChange={v => {setGpuState(v as GpuState);setJob(null);}} />
          <p role="status">{t(gpuState())}</p>
          <Show when={gpuState() === 'mlRejected'}>
            <p>{failureReport().failure.worker.stage} · {failureReport().failure.error_code}</p>
            <Button onClick={exportReport}>{t('mlReport')}</Button>
            <Show when={reportError()}><span role="alert">{t('mlFailed')}</span></Show>
            <Button disabled={busy()} aria-haspopup="dialog" onClick={() => setConfirm({model:current,action:'mlRetry'})}>{t('mlRetry')}</Button>
          </Show>
          <div class="system-actions">
            <Button disabled={busy() || !['mlReady','mlEngaged'].includes(gpuState())} aria-haspopup="dialog" onClick={() => setConfirm({model:current,action:'mlCompile'})}>{t('mlCompile')}</Button>
            <Button disabled={busy() || !['mlActive','mlRecovery','mlWaiting','mlEngaged'].includes(gpuState())}
              aria-haspopup="dialog" onClick={() => setConfirm({model:current,action:'mlRestart'})}>{t('mlRestart')}</Button>
          </div>
          <Checkbox label={t('mlFailure')} checked={fail()} onChange={setFail} disabled={busy()} />
          {feedback()}
        </div>
      </Show>
    </TabPanel>
    <TabPanel idPrefix="models" class="models-panel models-panel--vision" value="onnx" active={panel() === 'onnx'}>
      <Show when={panel() === 'onnx'}><VisionPanel /></Show>
    </TabPanel>
    <Dialog open={!!confirm()} title={confirm() ? t(confirm()!.action) : ''} closeLabel={t('close')} onClose={() => setConfirm(null)}
      footer={<><Button onClick={() => setConfirm(null)}>{t('cancel')}</Button>
        <Button variant={confirm()?.action === 'mlDelete' ? 'danger' : 'primary'} onClick={() => confirm() && run(confirm()!)}>{t('actionRun')}</Button></>}>
      <Show keyed when={confirm()}>{task => <>
        <strong>{task.model.name}</strong>
        <p>{t(task.action === 'mlCompile' ? 'mlCompileHint' : task.action === 'mlRetry' ? 'mlRejected' :
          task.action === 'mlSwitch' ? experimental(task.model) ? 'mlWarning' : 'mlRestartHint' : 'mlDemo')}</p>
      </>}</Show>
    </Dialog>
  </>;
}
