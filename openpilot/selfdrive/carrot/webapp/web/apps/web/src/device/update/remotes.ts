import { apiJson, HttpError, type GitRemoteChange, type GitRemotes, type paths } from '@carrot/protocol';

const path = '/api/v1/system/update/remotes' satisfies keyof paths;

export function validName(name: string) {
  return !!name && !/^[.-]|[\p{Cc}\s~^:?*\[\\/@]|\.\.|\.$|\.lock$/u.test(name);
}

export function validUrl(url: string) {
  if (/[\p{Cc}\s?#\\]/u.test(url)) return false;
  if (/^git@(?!-)[^@/%:]+:\/*[^/]/.test(url)) return true;
  if (!/^(?:https:\/\/|ssh:\/\/(?:git@)?)(?!-)[^/@%]+\/+[^/]/.test(url)) return false;
  try {
    const parsed = new URL(url);
    return !!parsed.hostname && !parsed.password;
  } catch {
    return false;
  }
}

/** The owner and project of a repository address, without its host. */
export function repositoryName(url?: string | null) {
  return url?.replace(/^(?:[a-z]+:\/\/[^/]+\/|git@[^:]+:)\/*/, '').replace(/\/*$/, '').replace(/\.git$/, '') || undefined;
}

export async function requestRemotes(signal: AbortSignal, body?: GitRemoteChange): Promise<GitRemotes> {
  const options = { signal, timeoutMs: 30_000 };
  const data = body ? await apiJson('post', path, { ...options, body }) : await apiJson('get', path, options);
  if (typeof data?.revision !== 'string' || !data.revision || !Array.isArray(data.remotes)
    || !data.remotes.every(item => typeof item?.name === 'string' && !!item.name
      && (item.url == null || (typeof item.url === 'string' && validUrl(item.url))))
    || new Set(data.remotes.map(item => item.name)).size !== data.remotes.length
    || (body && (data.revision === body.expected || !data.remotes.some(item => item.name === body.name && item.url === body.url))))
    throw new HttpError('invalid');
  return data;
}
