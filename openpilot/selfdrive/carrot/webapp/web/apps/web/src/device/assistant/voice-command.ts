import { apiJson, HttpError, type AssistantPermissionRequest, type SettingsSnapshot } from '@carrot/protocol';
import { itemTitle } from '../settings/queries';
import { roleKey, validToken } from './session';

type Command = Extract<AssistantPermissionRequest, { action: 'execute' }>['command'];
type Role = 'settings' | 'drive';

function grant(role: Role) {
  try {
    const token = localStorage.getItem(roleKey(role));
    if (validToken(token)) return token;
  } catch { /* Storage may be unavailable in a WebView. */ }
}

async function execute(role: Role, token: string, command: Command) {
  const reply = await apiJson('post', role === 'drive' ? '/api/v1/assistant/drive' : '/api/v1/assistant/settings', {
    body: { action: 'execute', token, command }, timeoutMs: Math.max(1, command.expires_at - Date.now()),
  });
  return reply.status === 'result' ? reply.result : undefined;
}

export async function direction(action: string, id: string, expires_at: number) {
  const token = grant('drive');
  if (!token) return 'permission';
  try {
    const reply = await apiJson('post', '/api/v1/assistant/drive', {
      body: { action: 'execute', token, command: { action, id, expires_at, operation: 'execute' } },
      timeoutMs: Math.max(1, expires_at - Date.now()),
    });
    return reply.status === 'drive' && reply.id === id ? reply.state : 'unverified';
  } catch (error) {
    return error instanceof HttpError && error.status === 403 ? 'permission' : 'unverified';
  }
}

const normalize = (text: string) => text.normalize('NFKC').replace(/\s+/g, '').toLowerCase();
const short = (text: string) => text.split(/[:：]/, 1)[0].replace(/\s*\([^()]*\)\s*$/, '').trim();

export function spokenTitle(data: SettingsSnapshot, name: string, language: string) {
  return short(itemTitle(data.items[name], name, language === 'ko' ? 'ko' : 'en')) || name;
}

function resolve(data: SettingsSnapshot, spoken: string) {
  const needle = normalize(spoken);
  const matches = Object.entries(data.items).filter(([name, item]) => {
    const aliases = [name, item.title.ko, item.title.en];
    // Keep the numbered acceleration phrases understood by the Android recognizer.
    const acceleration = /^CruiseMaxVals(\d+)$/.exec(name);
    if (acceleration) aliases.push('acceleration setting ' + acceleration[1]);
    if (acceleration?.[1] === '0') aliases.push('가속도 설정 영', '가속도 설정 공', '가속도 설정 제로', 'acceleration setting zero');
    return aliases.some(alias => normalize(alias) === needle || normalize(short(alias)) === needle);
  });
  return matches.length === 1 ? matches[0][0] : undefined;
}

export async function assignSetting(
  catalog: () => Promise<SettingsSnapshot>, spoken: string, value: number, id: string, expires_at: number,
  current: () => boolean, language?: string,
) {
  const token = grant('settings');
  if (!token) return { status: 'permission' };
  const data = await catalog();
  const name = language ? spoken : resolve(data, spoken);
  if (!name || !Object.hasOwn(data.items, name)) return { status: 'unknown' };
  const label = language ? spokenTitle(data, name, language) : spoken;
  const valid = () => current() && grant('settings') === token;
  const next = () => btoa(String.fromCharCode(...crypto.getRandomValues(new Uint8Array(32))))
    .replaceAll('+', '-').replaceAll('/', '_').replaceAll('=', '');
  const unknown = { status: 'unverified' };
  try {
    if (!valid()) return unknown;
    const read = await execute('settings', token, { operation: 'read', name, id: next(), expires_at });
    if (!valid() || read?.status !== 'read' || read.name !== name) return unknown;
    if (value < read.min || value > read.max) return { status: 'range', min: read.min, max: read.max };
    if (value === read.current) return { status: 'unchanged', current: value, label };
    const proposal = await execute('settings', token, {
      operation: 'prepare', mode: 'absolute', name, value, id: next(), expires_at,
    });
    if (!valid() || proposal?.status !== 'prepared' || !('name' in proposal) || proposal.name !== name
      || proposal.current !== read.current || proposal.proposed !== value || !validToken(proposal.proposal_id)) return unknown;
    const result = await execute('settings', token, {
      operation: 'commit', proposal_id: proposal.proposal_id, id, expires_at,
    });
    if (result?.status !== 'applied' || result.name !== name || result.current !== value) return unknown;
    return { status: 'applied', current: value, label };
  } catch (error) {
    return error instanceof HttpError && error.status === 403 ? { status: 'permission' } : unknown;
  }
}
