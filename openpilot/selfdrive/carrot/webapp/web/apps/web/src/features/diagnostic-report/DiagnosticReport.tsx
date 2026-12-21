import { Show, createSignal } from 'solid-js';
import { Button } from '@carrot/ui';
import { localizedLabel, type SystemCatalog } from '@/entities/system';
import { locale, t } from '@/shared/i18n';
import { useUptimeLabel } from './uptime';
import { remoteStatus, diagnosticStatus } from './connectionStatus';
import './diagnostic-report.css';

// Export only display summaries. Never serialize the catalog, session output or identifiers.
function reportText(catalog: SystemCatalog, uptime: string): string {
  const lang = locale();
  const device = catalog.deviceStatus
    .filter(({ id }) => ['software', 'model', 'thermal'].includes(id))
    .map(({ label, value }) => `${localizedLabel(label, lang)}: ${localizedLabel(value, lang)}`);
  device.push(t('depthBoot') + ': ' + uptime);
  const connections = [t('bluetoothTitle') + ': ' + remoteStatus()];
  for (const row of catalog.diagnostics.rows) {
    const status = diagnosticStatus(row);
    if (row.connection && status) connections.push(localizedLabel(row.title, lang) + ': ' + status);
  }
  return [t('systemReportTitle'), '', ...device, '', ...connections].join('\n');
}

export function DiagnosticReport(props: { catalog: SystemCatalog }) {
  const uptime = useUptimeLabel();
  const [failed, setFailed] = createSignal(false);
  const save = () => {
    setFailed(false);
    const file = document.createElement('a');
    let url: string | undefined;
    try {
      url = URL.createObjectURL(new Blob([reportText(props.catalog, uptime())], { type: 'text/plain;charset=utf-8' }));
      file.href = url;
      file.download = 'carrot-diagnostics-simulated.txt';
      document.body.append(file);
      file.click();
    } catch {
      setFailed(true);
    } finally {
      file.remove();
      if (url) window.setTimeout(URL.revokeObjectURL, 1000, url);
    }
  };
  return (
    <div class="system-report">
      <p class="cw-supporting-text">{t('systemReportScope')}</p>
      <Button variant="secondary" size="sm" onClick={save}>{t('systemReportSave')}</Button>
      <Show when={failed()}>
        <label class="cw-manual-field">
          <span role="alert">{t('systemReportError')}</span>
          <textarea readonly rows={6} value={reportText(props.catalog, uptime())} onFocus={(event) => event.currentTarget.select()} />
        </label>
      </Show>
    </div>
  );
}
