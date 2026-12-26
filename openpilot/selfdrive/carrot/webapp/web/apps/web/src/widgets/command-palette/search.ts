import {
  formatDashcamTimeRange, formatLocalDateTime, routeTitle, type LogsSnapshot,
} from '@/entities/logs';
import {
  categoryMatches, categoryVisibleCount, formatSettingValue, itemTitle, localizedText, searchSettings,
  settingDefault, settingValue, settingsProfiles, type SettingsCatalog,
} from '@/entities/settings-catalog';
import { localizedLabel, systemPreferences, systemSummaries, type SystemCatalog, type SystemLabel } from '@/entities/system';
import { deviceGroups } from '@/entities/vehicle';
import { locale, t } from '@/shared/i18n';
import { gitToolsPath } from '@/shared/navigation';

export interface Destination {
  title: string;
  path: string;
  detail?: string;
  value?: string;
  terms?: string[];
}

const normalize = (text: string) => text.normalize('NFC').trim().toLowerCase();

// Build localized search text once per source revision, independently of the query.
export function indexDestinations(entries: Destination[]) {
  const index = entries.map((entry) => ({
    entry,
    title: normalize(entry.title),
    text: normalize([entry.title, entry.detail, entry.value, ...(entry.terms ?? [])].join(' ')),
  }));
  return (query: string, exclude?: Set<Destination>): Destination[] => {
    const needle = normalize(query);
    const words = needle.split(/\s+/);
    const ranks: Destination[][] = [[], [], [], []];
    for (const { entry, title, text } of index) {
      if (exclude?.has(entry) || !words.every((word) => text.includes(word))) continue;
      const rank = title === needle ? 0 : title.startsWith(needle) ? 1 : title.includes(needle) ? 2 : 3;
      ranks[rank].push(entry);
    }
    return ranks.flat();
  };
}

// Search action labels but navigate only to their owning task. Never dispatch an action.
function systemDestinations(catalog: SystemCatalog): Destination[] {
  const label = (text: SystemLabel) => localizedLabel(text, locale());
  const updateTerms = (actions: SystemCatalog['update']['actions']) =>
    actions.map(action => [label(action.label), action.command].filter(Boolean).join(' '));
  const labels = {
    update: updateTerms([...catalog.update.actions, ...catalog.update.quick]),
    models: [...catalog.models.rows.map((row) => row.name), ...catalog.models.actions.map((action) => label(action.label))],
    backup: catalog.backup.rows.map((row) => label(row.title)),
    diagnostics: catalog.diagnostics.rows.map((row) => label(row.title)),
    danger: catalog.danger.groups.flatMap((group) => group.rows.map((row) => label(row.title))),
  };
  const destinations = systemSummaries(catalog, locale()).map((task) => ({
    title: task.name,
    path: '/system/' + task.id,
    detail: [t('navSystem'), task.description].join(' › '),
    terms: [task.id, ...labels[task.id]],
  }));
  return [...destinations, {
    title: t('maintainAdvanced'), path: gitToolsPath,
    detail: [t('navSystem'), destinations.find(item => item.path === '/system/update')?.title].join(' › '),
    terms: updateTerms(catalog.update.advanced),
  }];
}

export function menus(system: SystemCatalog | null): Destination[] {
  const support = system?.terminal;
  const roots: Destination[] = [
    { title: t('navDrive'), path: '/drive', terms: ['drive', t('driveSound'), t('driveRecord'), t('driveControlDock')] },
    { title: t('navLogs'), path: '/logs', terms: ['logs'] },
    { title: t('navSettings'), path: '/settings', terms: ['settings'] },
    { title: t('navSystem'), path: '/system', terms: ['system', t('systemDeviceInfoTitle'), t('systemStatusTitle')] },
    { title: t('navTerminal'), path: '/terminal', terms: [
      'terminal', 'shell', t('termSupport'),
      ...(support ? support.actions.map(item => localizedLabel(item.label, locale())) : []),
    ] },
  ];
  const group = (id: string) => '/settings?group=' + encodeURIComponent(id);
  return [
    ...roots,
    { title: t('appVehicle'), path: '/system?panel=vehicle', detail: t('navSystem'), terms: [t('systemVehicleDesc')] },
    ...systemPreferences.map(({ path, title, detail }) => ({
      title: t(title), path, detail: t(detail),
      terms: title === 'prefNavigation' ? [t('prefMapTheme'), t('prefMapType')] : [t('dvDevice')],
    })),
    ...deviceGroups.slice(1).map(({ id, title }) => ({
      title: t(title), path: '/system/device?group=' + id, detail: t('setupDevice'),
    })),
    ...(system?.diagnostics.rows.filter((row) => row.id !== 'chatgpt').map((row) => ({
      title: localizedLabel(row.title, locale()), detail: localizedLabel(row.description, locale()),
      terms: row.id === 'upload' ? ['upload'] : [],
      path: row.id === 'device-info' ? '/system?panel=info' : '/system/diagnostics?focus=' + encodeURIComponent(row.id),
    })) ?? []),
    { title: t('asTitle'), path: '/system/diagnostics/assistant', detail: t('asPairTitle'), terms: ['ChatGPT', 'assistant', t('depthAssistant')] },
    { title: t('depthObdDiagnostics'), path: '/system/diagnostics/obd', detail: t('navSystem'), terms: ['OBD2', 'BLE', 'DTC'] },
    { title: t('mlOnnx'), path: '/system/models?panel=onnx', detail: t('navSystem'), terms: ['xiaoge', 'ONNX'] },
    { title: t('settingDepthCode'), path: '/settings?panel=fingerprint', detail: t('navSettings'), terms: ['fingerprint', t('settingDepthBaseline')] },
    { title: t('liveDemo'), path: '/drive?demo=1', detail: t('liveAbout'), terms: [t('liveMapbox'), t('driveDisplay'), t('prefVolume'), 'TPMS'] },
    {
      title: t('destinationTitle'), path: '/drive?panel=destination', detail: t('destinationSearch'),
      terms: [t('destinationMenu'), t('systemRouteAliases'), 'navigation', 'Mapbox', 'Nav Map'],
    },
    {
      title: t('bluetoothTitle'), path: '/system/diagnostics/bluetooth', detail: t('systemRemoteDetail'),
      terms: [t('systemRemoteAliases'), 'Bluetooth', 'HID', 'B1'],
    },
    {
      title: t('driveLayoutTitle'), path: '/drive?panel=layout', detail: t('navDrive'),
      terms: [t('driveLayoutHud'), t('driveLayoutMode'), t('driveLayoutRatio'), t('driveContentVision'),
        t('driveContentNavigation'), t('driveContentInsights')],
    },
    { title: t('logsFilterDashcam'), path: '/logs', detail: t('navLogs'), terms: [t('logsSend'), t('logsDownload')] },
    { title: t('logsFilterScreen'), path: '/logs?filter=screen', detail: t('navLogs'), terms: [t('logsFileInfoTitle')] },
    { title: t('settingsFavoritesTitle'), path: group('__favorites'), detail: t('navSettings') },
    { title: t('settingsModifiedTitle'), path: group('__modified'), detail: t('navSettings') },
    { title: t('settingsProfilesTitle'), path: '/settings?profiles=1', detail: t('navSettings'), terms: [t('settingsProfilesDefault')] },
    ...settingsProfiles().map((profile) => ({
      title: profile.name, path: group('__profile:' + profile.id), detail: t('settingsProfilesTitle'),
    })),
    ...(system ? systemDestinations(system) : []),
    { title: t('prefAuto'), path: '/system/update', detail: t('navSystem'), terms: [t('prefReboot')] },
  ];
}

export function categories(catalog: SettingsCatalog) {
  const groups = catalog.categories.flatMap((category) => category.groups.map((group) => ({
    title: localizedText(group.labels, locale(), group.id),
    detail: localizedText(category.labels, locale(), category.id),
    path: '/settings/' + category.id + '?group=' + encodeURIComponent(group.id),
    terms: [group.id],
  })));
  const matchGroups = indexDestinations(groups);
  return (query: string) => {
    const roots: Destination[] = categoryMatches(catalog, query, locale()).map((category) => ({
      title: localizedText(category.labels, locale(), category.id),
      path: '/settings/' + category.id + (category.groups.length ? '?group=' + encodeURIComponent(category.groups[0].id) : ''),
      value: t('settingsCategoryCount', { count: categoryVisibleCount(category) }),
    }));
    return [...roots, ...matchGroups(query)];
  };
}

export function settings(catalog: SettingsCatalog) {
  const toResult = ({ item, category, group }: SettingsCatalog['searchIndex'][number]) => ({
    title: itemTitle(item, locale()),
    detail: [localizedText(category.labels, locale()), localizedText(group.labels, locale())].join(' › '),
    value: formatSettingValue(item, settingValue(item.name) ?? settingDefault(item), locale()),
    path: '/settings/' + category.id + '?' + new URLSearchParams({ group: group.id, item: item.name }),
  });
  const byName = new Map(catalog.searchIndex.map((entry) => [entry.item.name, toResult(entry)]));
  const matchValues = indexDestinations([...byName.values()]);
  return (query: string) => {
    // Preserve the catalog's ranked title/key, NFC and Korean initial matches.
    const ranked = searchSettings(catalog, query, locale()).map(({ item }) => byName.get(item.name)!);
    return [...ranked, ...matchValues(query, new Set(ranked))];
  };
}

export function recordings(snapshot: LogsSnapshot) {
  const entries: Destination[] = [];
  const clips: Destination[] = [];
  const analysis: Destination[] = [];
  for (const record of snapshot.records) {
    if (record.kind === 'screen') {
      const date = formatLocalDateTime(record.startEpoch);
      entries.push({
        title: record.name, path: '/logs?filter=screen&video=' + encodeURIComponent(record.id),
        detail: [t('logsFilterScreen'), date].join(' · '),
        terms: [record.id, record.startLabel, date.replaceAll('-', '.')],
      });
      continue;
    }
    const first = record.segments[0];
    if (!first) continue;
    const trip = routeTitle(record.route);
    const range = formatDashcamTimeRange(record.routeStartEpoch, record.routeEndEpoch);
    const terms = [t('logsFilterDashcam'), record.route, range.replaceAll('.', '-'), range.replaceAll('.', '')];
    entries.push({
      title: [t('navDrive'), trip].join(' · '), path: '/logs?video=' + encodeURIComponent(first.videoId),
      detail: [range, t('logsSegmentCount', { count: record.segments.length })].join(' · '), terms,
    });
    for (const segment of record.segments) {
      const date = formatDashcamTimeRange(segment.startEpoch, segment.endEpoch);
      const label = t('logsSegmentIndex', { index: segment.index + 1 });
      const path = '/logs?video=' + encodeURIComponent(segment.videoId);
      const name = segment.folder + '.mp4';
      const title = [label, formatLocalDateTime(segment.startEpoch)].join(' · ');
      const terms = [segment.videoId, date, date.replaceAll('.', '-'), date.replaceAll('.', ''), t('logsFilterDashcam')];
      clips.push({ title, detail: name, path, terms });
      if (segment.replaySegmentId) {
        analysis.push({
          title: [t('replayTabAnalysis'), title].join(' · '), detail: name, path,
          terms: [...terms, segment.replaySegmentId, t('driveReplayHeading')],
        });
      }
    }
  }
  return { entries: indexDestinations(entries), clips: indexDestinations(clips), analysis: indexDestinations(analysis) };
}

// Date and filename searches show one row per clip. A replay-specific match
// can still land directly on the analysis panel for the same segment.
export function searchRecordings(index: ReturnType<typeof recordings>, query: string): Destination[] {
  const videos = [...index.entries(query), ...index.clips(query)];
  const visible = new Set(videos.map(({ path }) => path));
  const panels = index.analysis(query)
    .filter(({ path }) => !visible.has(path))
    .map((item) => ({ ...item, path: item.path + '&analysis=1' }));
  return [...videos, ...panels];
}
