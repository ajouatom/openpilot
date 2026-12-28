import type { Labels } from './labels';

/** What the installed server knows beyond the model snapshot: the last drive, the bundles on disk and the Jetlink host. */
export type ModelLibrary = {
  library: {
    effective: string;
    models: { id: string; name: string; noo: boolean; host_only: boolean; jetson_sha256: string }[];
    internal_model?: {
      models: { id: string; name: string; available: boolean }[];
      /** What the driving model loaded at the last start. Missing until the first drive. */
      last?: { selected: string; running: string; error?: string | null } | null;
    };
    /** The choice handed to the Jetlink host. */
    app_pick?: { model: string; failed: boolean };
  };
  jetlink?: {
    sha256?: string | null;
    preparation?: { stage?: string; message?: string; fraction?: number } | null;
  } | null;
};

const v8 = 'springbock-noo-v8';
const cinque = '09d080f36965bb2a0790500452bd328aa03c484d0222aa79d1ad9f021a522aec';

/** A choice that failed to load is visible without reading logs. */
export function lastDrive({ library }: ModelLibrary, pending: string, t: Labels) {
  const internal = library.internal_model;
  const last = internal?.last;
  if (!last?.running) return;
  const name = (id: string) => internal!.models.find(model => model.id === id)?.name ?? id;
  const running = t.lastDrive + ': ' + name(last.running);
  if (last.error) return `${running} · ${name(last.selected)} ${t.internalFailed} (${last.error})`;
  return last.selected === pending ? running : `${running} · ${name(pending)} ${t.internalNext}`;
}

export const installed = (data: ModelLibrary | undefined, id: string) =>
  data?.library.internal_model?.models.find(model => model.id === id)?.available !== false;

export const hostOnly = (data: ModelLibrary | undefined, id: string) =>
  !!data?.library.models.find(model => model.id === id)?.host_only;

// NOO v8 and Springbock with Parallax run the same graph on a Jetson; this boot's model tells them apart.
function hostModel({ library }: ModelLibrary, sha: string, t: Labels) {
  const known = library.models.find(model => model.jetson_sha256 === sha);
  if (known?.id === v8 && library.effective !== v8) return 'Springbock + Parallax V4.2.14 · ' + t.noNav;
  if (known) return known.name + ' · ' + (known.noo ? t.noo : t.noNav);
  return sha === cinque ? 'Cinque v2' : sha.slice(0, 12);
}

/** The model the Jetlink host runs or prepares. */
export function hostLine(data: ModelLibrary, t: Labels) {
  const sha = data.jetlink?.sha256?.toLowerCase();
  if (!sha || !/^[0-9a-f]{64}$/.test(sha)) return;
  const { stage, message, fraction } = data.jetlink?.preparation ?? {};
  const model = hostModel(data, sha, t);
  return stage ? `${t.hostPreparing}: ${model} · ${message || stage}${fraction ? ` · ${Math.round(fraction * 100)}%` : ''}`
    : `${t.hostRunning}: ${model}`;
}

export function picked({ library }: ModelLibrary, t: Labels) {
  const pick = library.app_pick;
  const model = pick && library.models.find(model => model.id === pick.model);
  return model && `${t.appPick}: ${model.name}${pick!.failed ? ' · ' + t.appPickFailed : ''}`;
}

/** The current choice did not reach the Jetlink host, so choosing it again sends it again. */
export function resendable(data: ModelLibrary | undefined, id: string) {
  const pick = data?.library.app_pick;
  // An app has no Parallax and gets standard Springbock instead of NOO v8.
  return !!pick && (pick.failed || pick.model !== (id === v8 ? 'springbock' : id));
}
