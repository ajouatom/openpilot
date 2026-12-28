import { createSignal } from 'solid-js';
import history from './generated/history.json';

// Match the default git_log batch. Search covers the full local preview.
export const commitPageSize = 20;
const current = history[0];
const release = { committedAt: null, hash: 'f10a7d209', message: 'Carrot Web preview · v0.9.3' };
const previewBranch = 'preview';
const branches = {
  [previewBranch]: [release, ...history],
  'carrot-wip': history,
  'c3-wip': [{ committedAt: null, hash: 'f2118063e', message: 'Tune steering torque recovery timing' }],
};
type Branch = keyof typeof branches;
const [branch, setBranch] = createSignal<Branch>(previewBranch);
const [heads, setHeads] = createSignal<Partial<Record<Branch, string>>>({ [previewBranch]: current.hash });
const [tracking, setTracking] = createSignal('origin');
const [worktree, setWorktree] = createSignal({ staged: 2, modified: 1 });
// Simulate the next update operation even after returning from the Git tools screen.
export const [failNextUpdate, setFailNextUpdate] = createSignal(false);
export { worktree };

export function resetChanges(mode: string) {
  if (mode === 'hard') setWorktree({ staged: 0, modified: 0 });
  if (mode === 'mixed') setWorktree(prev => ({ staged: 0, modified: prev.modified + prev.staged }));
}

export const repositoryChoices = ['demo/openpilot', 'upstream/openpilot'];
// Keep the release description and install eligibility together across navigation.
const [lastUpdate, setLastUpdate] = createSignal<ReturnType<typeof updateSummary>>();
export { lastUpdate };
const [remotes, setRemotes] = createSignal<Record<string, string>>({ origin: repositoryChoices[0] });
const latest = () => branches[branch()][0].hash;
const head = () => heads()[branch()] ?? latest();
export { head as installedCommit, branch as installedBranch };

// git_sync keeps the checked-out branch. Other branches start at their remote tip on next checkout.
export function syncBranches() {
  setHeads({ [branch()]: head() });
}
function versionFor(hash: string) {
  return hash === release.hash ? 'v0.9.3' : 'v0.9.2';
}
export const maintenanceTag = () => versionFor(head());
export const maintenanceVersion = () => [maintenanceTag(), branch(), head()].join(' · ');
// The install receipt also contains commits. Count only a check for the current head.
export function pendingCommitCount() {
  const result = lastUpdate();
  return result?.before === head() && result.after === latest() ? result.commit_count : 0;
}
export const maintenanceAvailable = () => pendingCommitCount() > 0;

export function gitLog() {
  const all = branches[branch()];
  const start = all.findIndex(item => item.hash === head());
  return { current_commit: head(), commits: all.slice(start) };
}

export function branchList() {
  const remote_urls = remotes();
  const names = Object.keys(branches) as Branch[];
  const branch_items = Object.keys(remote_urls).flatMap(remote =>
    names.map(name => ({ kind: 'remote', ref: remote + '/' + name, remote, name, label: name })));
  return { branch_items, upstream: tracking() + '/' + branch(), current_branch: branch(), remote_urls, remotes: Object.keys(remote_urls) };
}

export function branchPreview(name: Branch) {
  const tip = branches[name][0];
  return { ...tip, version: versionFor(tip.hash) };
}

function changesSince(before: string) {
  const all = branches[branch()];
  const commits = all.slice(0, all.findIndex(item => item.hash === before));
  const after = latest();
  return { updated: commits.length > 0, before, after, version: versionFor(after), commit_count: commits.length, commits };
}

export function updateSummary() {
  return changesSince(head());
}

export function checkUpdate() {
  setLastUpdate(updateSummary());
}

export function changeHead(hash: string) {
  if (!branches[branch()].some(item => item.hash === hash)) return;
  resetChanges('hard');
  // Installing shows what was applied. Rolling back previews what can be installed again.
  setLastUpdate(hash === latest() ? updateSummary() : changesSince(hash));
  setHeads(values => ({ ...values, [branch()]: hash }));
}

export function checkout(ref: string, reset: boolean) {
  const item = branchList().branch_items.find(entry => entry.ref === ref);
  if (!item) return;
  setTracking(item.remote);
  setBranch(item.name);
  resetChanges('hard');
  if (reset) setHeads(values => ({ ...values, [item.name]: branches[item.name][0].hash }));
  setLastUpdate(undefined);
}

export function changeRemote(name: string, url: string) {
  setRemotes(values => ({ ...values, [name]: url }));
  setLastUpdate(undefined);
}
