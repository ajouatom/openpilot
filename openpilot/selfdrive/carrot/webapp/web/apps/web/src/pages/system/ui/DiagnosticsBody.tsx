import { For, Show, createEffect } from 'solid-js';
import { useSearchParams } from '@solidjs/router';
import { Switch } from '@carrot/ui';
import { currentDestination, destinationName, mapboxConfigured, setMapboxConfigured } from '@/entities/destinations';
import { localizedLabel, type SystemCatalog, type SystemDiagnosticRow } from '@/entities/system';
import { locale, t } from '@/shared/i18n';
import { hasListPosition } from '@/shared/navigation';
import { UploadPreferences } from '@/features/web-preferences';
import { SystemActionRow, SystemDisclosureButton, SystemLinkRow } from './SystemLinkRow';
import { MapboxManager, SshManager } from './CredentialSamples';
import { SampleClock, SampleConsole, SampleTransfer } from './DiagnosticTools';
import './diagnostic-depth.css';
import { DiagnosticReport, diagnosticStatus, remoteStatus } from '@/features/diagnostic-report';

export function DiagnosticsBody(props: {
  catalog: SystemCatalog;
  onOpenDeviceInfo?: () => void;
}) {
  const [query, setQuery] = useSearchParams();
  const focusRows = new Map<string, HTMLButtonElement>();
  // Returning from a child page keeps the disclosure open, but the saved
  // child link owns focus. Only fresh links and new toggles focus the panel.
  let restoring = hasListPosition();
  createEffect(
    () => query.focus,
    (focus) => {
      if (restoring) {
        restoring = false;
        return;
      }
      if (typeof focus !== 'string') return;
      const frame = requestAnimationFrame(() => {
        const target = focusRows.get(focus);
        if (!target?.isConnected) return;
        target.focus({ preventScroll: true });
        // Reveal the expanded fields as well as the trigger, respecting the shell's scroll padding.
        target.closest('li')?.scrollIntoView({ block: 'nearest' });
      });
      return () => cancelAnimationFrame(frame);
    },
  );

  const renderRow = (row: SystemDiagnosticRow) => {
    if (row.id === 'chatgpt') {
      return <SystemLinkRow path="/system/diagnostics/assistant" title={localizedLabel(row.title, locale())}
        detail={localizedLabel(row.description, locale())} status={diagnosticStatus(row)} />;
    }
    if (row.id === 'device-info') {
      return <SystemActionRow title={localizedLabel(row.title, locale())}
        detail={localizedLabel(row.description, locale())} status={diagnosticStatus(row)}
        onClick={() => props.onOpenDeviceInfo?.()} />;
    }
    const isOpen = () => query.focus === row.id;
    const mapbox = row.id === 'mapbox-token';
    const panelId = 'system-result-' + row.id;
    return (
      <li>
        <SystemDisclosureButton
          register={(button) => { focusRows.set(row.id, button); }}
          expanded={isOpen()}
          panelId={panelId}
          title={localizedLabel(row.title, locale())}
          detail={localizedLabel(row.description, locale())}
          status={diagnosticStatus(row)}
          onToggle={() => setQuery({ focus: isOpen() ? null : row.id }, { replace: true, scroll: false })}
        />
        <Show when={isOpen()}>
          <div id={panelId} class="system-diagnostic-result">
            <Show when={row.id === 'upload'}><UploadPreferences /></Show>
            <Show when={mapbox} fallback={
              <>
                <Show when={row.id === 'ssh-keys'}><SshManager /></Show>
                <Show when={row.id === 'system-console'}><SampleConsole output={props.catalog.terminal.content} /></Show>
                <Show when={row.id === 'tmux-capture' || row.id === 'tmux-send'}>
                  <p class="cw-supporting-text">{localizedLabel(row.result ?? row.message, locale())}</p>
                  <SampleTransfer output={props.catalog.terminal.content} send={row.id === 'tmux-send'} />
                </Show>
                <Show when={row.id === 'time-sync'}><SampleClock /></Show>
              </>
            }>
              <div class="system-mapbox-option">
                <label class="cw-section-label" for="mapbox-demo">{t('systemMapboxDemo')}</label>
                <Switch id="mapbox-demo" label={t('systemMapboxDemo')} checked={mapboxConfigured()} onChange={setMapboxConfigured} />
              </div>
              <p class="cw-supporting-text">{t('systemMapboxNote')}</p>
              <MapboxManager />
              <a class="cw-btn cw-btn--secondary cw-btn--sm" href="#/navigation?from=system">{t('destinationSearch')}</a>
            </Show>
          </div>
        </Show>
      </li>
    );
  };

  const destinationDetail = () => {
    const place = currentDestination();
    return place ? destinationName(place) : t('systemRouteDetail');
  };
  return (
    <>
      <p class="cw-supporting-text">{t('systemDiagnosticPreview')}</p>
      <section class="system-action-group">
        <h2 class="cw-section-title">{t('systemConnections')}</h2>
        <ul class="system-list">
          <SystemLinkRow path="/system/diagnostics/bluetooth" title={t('bluetoothTitle')}
            detail={t('systemRemoteDetail')} status={remoteStatus()} />
          <SystemLinkRow path="/navigation?from=system" title={t('destinationTitle')} detail={destinationDetail()} />
          <For each={props.catalog.diagnostics.rows.filter((row) => row.connection)}>{renderRow}</For>
        </ul>
      </section>
      <section class="system-action-group">
        <h2 class="cw-section-title">{t('systemChecks')}</h2>
        <ul class="system-list">
          <SystemLinkRow path="/system/diagnostics/obd" title={t('depthObdDiagnostics')} detail={t('obdDetail')} />
          <For each={props.catalog.diagnostics.rows.filter((row) => !row.connection)}>{renderRow}</For>
        </ul>
      </section>
      <DiagnosticReport catalog={props.catalog} />
    </>
  );
}
