import { For, Show } from 'solid-js';
import type { ProfileInfo } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { profileLabels } from './profileLabels';
import './ProfileGit.css';

type Git = NonNullable<ProfileInfo['git']>;
type Ref = { kind: 'branch' | 'commit'; value: string; path: string };

function references({ branch, commit }: Git) {
  const refs: Ref[] = [];
  if (typeof branch === 'string' && branch.length <= 512 && !/[\s\\\uD800-\uDFFF]/u.test(branch)
    && branch.split('/').every(part => part && !part.startsWith('.'))) {
    refs.push({ kind: 'branch', value: branch, path: 'tree/' + branch.split('/').map(encodeURIComponent).join('/') });
  }
  if (typeof commit === 'string' && /^[a-f\d]{7,64}$/i.test(commit)) {
    refs.push({ kind: 'commit', value: commit.slice(0, 7), path: 'commit/' + commit });
  }
  return refs;
}

function github(repository: Git['repository']) {
  if (typeof repository !== 'string') return;
  try {
    const url = new URL(repository);
    if (url.protocol === 'https:' && url.host === 'github.com' && repository === url.origin + url.pathname
      && /^\/[\w.-]+\/[\w.-]+$/.test(url.pathname)) return repository + '/';
  } catch {
    // An unreadable repository still leaves a useful branch or hash.
  }
}

export function ProfileGit(props: { git: Git; locale: Locale }) {
  const t = () => profileLabels[props.locale];
  const base = () => github(props.git.repository);
  return (
    <div class="app-prefs-group__actions profile-git">
      <For each={references(props.git)}>{ref =>
        <Show when={base()} fallback={<span class="cw-supporting-text">{t()[ref.kind]} <bdi>{ref.value}</bdi></span>}>
          {url =>
            <a class="cw-btn cw-btn--sm" href={url() + ref.path} target="_blank"
              rel="external noopener noreferrer" referrerpolicy="no-referrer">
              <span>{t()[ref.kind]} <bdi>{ref.value}</bdi></span>
              <span class="cw-visually-hidden"> ({t().newTab})</span>
            </a>
          }
        </Show>
      }</For>
    </div>
  );
}
