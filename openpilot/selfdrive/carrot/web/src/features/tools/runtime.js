import { localVoice } from './local_voice.js';
"use strict";

import { handleWebAutoUpdateStatus, openWebSettingsDialog } from "./web_settings/controller.js";
import { openAssistantDialog } from "./assistant.js";
import {
  bindToolsDeviceInfoCopy,
  buildToolsDeviceInfoDialog,
  legacyToolsDeviceInfo,
} from "./device_info.js";

// Tools page — meta info, output console, action runners, initToolsPage which
// binds all the tool buttons. (Branch picker modal + branch utilities live in
// pages/branch.js since they are also used by the standalone Branch page.)

let toolsMetaLoadPromise = null;
let toolsMetaLoadedAt = 0;
let toolsMetaLastValues = null;
let gitPullStatusPromise = null;
let gitPullStatusLoadedAt = 0;
let gitPullStatusTimer = null;
let gitPullStatusVisibilityBound = false;
let uiWarmupTimer = null;
let toolsLogHistoryClosing = false;

function isToolsPortraitMode() {
  if (window.CarrotLayout?.isWide?.()) return false;
  return Boolean(window.matchMedia?.("(max-width: 640px), (aspect-ratio < 13/10) and (max-width: 639px), (aspect-ratio < 13/10) and (max-height: 649px)")?.matches);
}

function pushToolsLogHistoryState() {
  if (CURRENT_PAGE !== "tools" || !isToolsPortraitMode() || history.state?.toolsLogPanel) return;
  const base = (history.state && history.state.page === "tools") ? history.state : { page: "tools" };
  history.pushState({ ...base, page: "tools", toolsLogPanel: true }, "");
}

function popToolsLogHistoryState() {
  if (!history.state?.toolsLogPanel || toolsLogHistoryClosing) return;
  toolsLogHistoryClosing = true;
  history.back();
  window.setTimeout(() => {
    toolsLogHistoryClosing = false;
  }, 360);
}

function bindToolsLogHistoryDismiss() {
  if (document.body?.dataset.toolsLogHistoryDismissBound === "1") return;
  if (document.body) document.body.dataset.toolsLogHistoryDismissBound = "1";
  window.addEventListener("popstate", (event) => {
    const page = document.getElementById("pageTools");
    if (!page?.classList.contains("tools-log-expanded")) return;
    setToolsLogExpanded(false, { syncHistory: false });
    toolsLogHistoryClosing = false;
    event.stopImmediatePropagation();
  }, true);
}

const GIT_PULL_STATUS_CLIENT_INTERVAL_MS = 10000;
const TOOLS_NOTIFICATION_MAX_ENTRIES = 20;

let toolsOutHistory = "";
let toolsOutCurrentBlock = "";
let toolsNotificationJobs = [];
let toolsNotificationRefreshPromise = null;
let toolsLogAttentionTimer = null;
let toolsMetaTickerRaf = 0;
let toolsUpdateAgoTimer = null;

function normalizeToolsOutText(s) {
  return String(s ?? "").replace(/\s+$/, "");
}

function pruneToolsOutHistoryText(text) {
  return normalizeToolsOutText(text)
    .split(/\n{2,}/)
    .map((entry) => entry.trim())
    .filter(Boolean)
    .slice(-TOOLS_NOTIFICATION_MAX_ENTRIES)
    .join("\n\n");
}

function toolJobTimestamp(job) {
  const updatedAt = Number(job?.updated_at || 0);
  const createdAt = Number(job?.created_at || 0);
  return Number.isFinite(updatedAt) && updatedAt > 0 ? updatedAt : (Number.isFinite(createdAt) ? createdAt : 0);
}

function sortToolNotificationJobs(jobs) {
  return jobs
    .slice()
    .sort((a, b) => toolJobTimestamp(b) - toolJobTimestamp(a))
    .slice(0, TOOLS_NOTIFICATION_MAX_ENTRIES)
    .sort((a, b) => toolJobTimestamp(a) - toolJobTimestamp(b));
}

function setToolNotificationJobs(jobs) {
  toolsNotificationJobs = sortToolNotificationJobs(Array.isArray(jobs) ? jobs.filter((job) => job?.id) : []);
}

function upsertToolNotificationJob(job) {
  if (!job?.id) return;
  const next = toolsNotificationJobs.filter((item) => item?.id !== job.id);
  next.push(job);
  setToolNotificationJobs(next);
}

async function refreshToolsNotificationJobs() {
  if (toolsNotificationRefreshPromise) return toolsNotificationRefreshPromise;
  toolsNotificationRefreshPromise = getJson("/api/tools/jobs")
    .then((res) => {
      setToolNotificationJobs(res.jobs || []);
      renderToolsOut();
      return toolsNotificationJobs;
    })
    .finally(() => {
      toolsNotificationRefreshPromise = null;
    });
  return toolsNotificationRefreshPromise;
}

function scrollToolsLogToBottom(delay = 0) {
  window.setTimeout(() => {
    const target = document.querySelector("#toolsOut .tools-console-log__body") || document.getElementById("toolsOut");
    if (!target) return;
    target.scrollTop = target.scrollHeight;
  }, delay);
}

function syncToolsMetaTicker() {
  toolsMetaTickerRaf = 0;
  const status = document.querySelector("#toolsMeta .tools-meta__status");
  const track = status?.querySelector(".tools-meta__statusTrack");
  if (!status || !track) return;
  const overflow = track.scrollWidth > status.clientWidth + 3;
  status.classList.toggle("is-overflowing", overflow);
  if (!overflow) {
    track.style.removeProperty("--tools-meta-scroll-distance");
    track.style.removeProperty("--tools-meta-scroll-duration");
    return;
  }
  const distance = Math.max(18, Math.ceil(track.scrollWidth - status.clientWidth));
  track.style.setProperty("--tools-meta-scroll-distance", `${distance}px`);
  track.style.setProperty("--tools-meta-scroll-duration", `${Math.max(2.4, Math.min(6.2, distance / 58))}s`);
}

function requestToolsMetaTickerSync() {
  if (toolsMetaTickerRaf) cancelAnimationFrame(toolsMetaTickerRaf);
  toolsMetaTickerRaf = requestAnimationFrame(syncToolsMetaTicker);
}

function pulseToolsLogPanel() {
  const page = document.getElementById("pageTools");
  if (!page || page.classList.contains("tools-log-expanded")) {
    return;
  }
  page.classList.add("tools-log-attention");
  if (toolsLogAttentionTimer) window.clearTimeout(toolsLogAttentionTimer);
  toolsLogAttentionTimer = window.setTimeout(() => {
    page.classList.remove("tools-log-attention");
    toolsLogAttentionTimer = null;
  }, 3200);
}

function setToolsLogExpanded(expanded, options = {}) {
  const page = document.getElementById("pageTools");
  if (!page) return;
  const wasExpanded = page.classList.contains("tools-log-expanded");
  page.classList.toggle("tools-log-expanded", expanded);
  document.getElementById("toolsOut")?.setAttribute("aria-expanded", expanded ? "true" : "false");
  const meta = document.getElementById("toolsMeta");
  if (meta) meta.setAttribute("aria-expanded", expanded ? "true" : "false");
  if (expanded && !wasExpanded && options.syncHistory !== false) pushToolsLogHistoryState();
  if (!expanded && wasExpanded && options.syncHistory !== false) popToolsLogHistoryState();
  if (expanded) {
    page.classList.remove("tools-log-attention");
    if (toolsLogAttentionTimer) {
      window.clearTimeout(toolsLogAttentionTimer);
      toolsLogAttentionTimer = null;
    }
    window.CarrotToolsNotifications?.focusLatest?.({ expand: true, smoothOnce: true, stableDetail: true });
  }
  if (!window.CarrotToolsNotifications?.render) {
    scrollToolsLogToBottom();
    scrollToolsLogToBottom(280);
  }
}

function renderToolsOut() {
  const out = document.getElementById("toolsOut");
  if (!out) return;
  const historyText = normalizeToolsOutText(toolsOutHistory);
  const currentText = normalizeToolsOutText(toolsOutCurrentBlock);

  if (window.CarrotToolsNotifications?.render) {
    window.CarrotToolsNotifications.render(out, {
      jobs: toolsNotificationJobs,
      historyText,
      currentText,
    }, {
      onClear: clearToolsNotificationHistory,
      onClose: () => setToolsLogExpanded(false),
      autoFocusLatest: true,
    });
  } else {
    out.textContent = currentText || historyText || " ";
    requestAnimationFrame(() => scrollToolsLogToBottom());
    scrollToolsLogToBottom(280);
  }
}

async function clearToolsNotificationHistory() {
  const out = document.getElementById("toolsOut");
  const hasCards = Boolean(out?.querySelector(".tools-console-log__card"));
  if (hasCards) {
    out.classList.add("is-clearing");
    await new Promise((resolve) => window.setTimeout(resolve, 180));
  }
  toolsOutHistory = "";
  toolsOutCurrentBlock = "";
  let jobsAfterClear = [];
  try {
    const res = await requestJson("/api/tools/jobs", { method: "DELETE" });
    jobsAfterClear = res.jobs || [];
  } catch {
    jobsAfterClear = toolsNotificationJobs.filter((job) => String(job?.status || "") === "running");
  }
  out?.classList.remove("is-clearing");
  setToolNotificationJobs(jobsAfterClear);
  window.CarrotToolsNotifications?.resetDetail?.();
  renderToolsOut();
  if (!toolsNotificationJobs.length) setToolsLogExpanded(false);
}

function toolsOutSet(s) {
  toolsOutCurrentBlock = normalizeToolsOutText(s);
  renderToolsOut();
  pulseToolsLogPanel();
}

function toolsOutAppend(s) {
  const next = normalizeToolsOutText(s);
  if (!next) return;
  toolsOutHistory = pruneToolsOutHistoryText(toolsOutHistory ? `${toolsOutHistory}\n\n${next}` : next);
  renderToolsOut();
  pulseToolsLogPanel();
}

function toolsOutCommitCurrent() {
  if (!toolsOutCurrentBlock) return;
  toolsOutAppend(toolsOutCurrentBlock);
  toolsOutCurrentBlock = "";
  renderToolsOut();
}

function toolsLogNotice(message, options = {}) {
  const text = normalizeToolsOutText(message);
  if (!text) return;
  const label = options.label ? String(options.label).trim() : "notice";
  const now = Date.now() / 1000;
  const tempId = `client-${Math.round(now * 1000).toString(36)}`;
  upsertToolNotificationJob({
    id: tempId,
    action: label,
    payload: { notice: true },
    status: "done",
    log: text,
    progress: 100,
    message: "",
    result: { ok: true, out: text },
    created_at: now,
    updated_at: now,
  });
  renderToolsOut();
  pulseToolsLogPanel();
  postJson("/api/tools/jobs/notice", { action: label, message: text })
    .then((res) => {
      toolsNotificationJobs = toolsNotificationJobs.filter((job) => job?.id !== tempId);
      if (res.job) upsertToolNotificationJob(res.job);
      else setToolNotificationJobs(res.jobs || toolsNotificationJobs);
      renderToolsOut();
    })
    .catch(() => {
      toolsNotificationJobs = toolsNotificationJobs.filter((job) => job?.id !== tempId);
      toolsOutAppend(`[${label}]\n${text}`);
    });
  if (options.meta !== false) toolsMetaSet(text.split("\n")[0]);
  if (options.clearProgress !== false) toolsProgressSet(null, { active: false });
}

function renderGitPullStatus(status = {}) {
  const button = document.getElementById("btnGitPull");
  const badge = document.getElementById("gitPullBadge");
  const navButton = (typeof btnTools !== "undefined" && btnTools) ? btnTools : document.getElementById("btnTools");
  if (!button || !badge) return;

  const behind = Math.max(0, Number(status.behind || 0));
  const state = String(status.state || "");
  const autoUpdate = status.auto_update || {};
  const autoUpdateStatus = String(autoUpdate.status || "");
  const hasAutoUpdateError = ["error", "reboot_blocked"].includes(autoUpdateStatus);
  const waiting = (state === "busy" || autoUpdateStatus === "waiting") && !hasAutoUpdateError;
  const hasError = Boolean(state && !["ok", "busy"].includes(state)) || hasAutoUpdateError;
  const hasUpdates = behind > 0 && !hasError && !waiting;
  const label = waiting ? "…" : (hasUpdates ? (behind > 99 ? "99+" : String(behind)) : (hasError ? "X" : "✓"));
  button.classList.toggle("has-updates", hasUpdates);
  button.classList.toggle("is-current", !hasUpdates && !hasError && !waiting);
  button.classList.toggle("has-git-error", !hasUpdates && hasError);
  badge.hidden = false;
  badge.textContent = label;
  badge.dataset.state = waiting ? "waiting" : (hasUpdates ? "updates" : (hasError ? "error" : "current"));

  if (navButton) {
    navButton.classList.toggle("has-git-updates", hasUpdates);
    if (hasUpdates) navButton.dataset.gitBehind = label;
    else navButton.removeAttribute("data-git-behind");
  }

  if (waiting) {
    button.title = getUIText("web_auto_update_waiting", "Waiting for startup or another update to finish.");
  } else if (hasUpdates) {
    const upstream = String(status.upstream || "").trim();
    const suffix = upstream ? ` (${upstream})` : "";
    button.title = `${behind} commits available${suffix}`;
  } else if (hasError) {
    button.title = autoUpdate.error || autoUpdate.error_code || status.error || status.fetch_error || "git status unavailable";
  } else {
    button.title = "Up to date";
  }
}

async function refreshGitPullStatus(options = {}) {
  const force = options.force === true;
  const ttlMs = Number.isFinite(options.ttlMs) ? options.ttlMs : 60000;
  if (!force && gitPullStatusPromise) return gitPullStatusPromise;
  if (!force && hasFreshPageData(gitPullStatusLoadedAt, ttlMs)) return null;

  const url = `/api/tools/git_status${force ? "?force=1" : ""}`;
  gitPullStatusPromise = getJson(url)
    .then((status) => {
      gitPullStatusLoadedAt = Date.now();
      renderGitPullStatus(status);
      if (typeof handleWebAutoUpdateStatus === "function") handleWebAutoUpdateStatus(status);
      return status;
    })
    .catch((error) => {
      console.log("[GitStatus] check failed:", error);
      renderGitPullStatus({ behind: 0 });
      return null;
    })
    .finally(() => {
      gitPullStatusPromise = null;
    });
  return gitPullStatusPromise;
}

function startGitPullStatusPolling() {
  if (!gitPullStatusVisibilityBound) {
    gitPullStatusVisibilityBound = true;
    document.addEventListener("visibilitychange", () => {
      if (!document.hidden) refreshGitPullStatus({ force: true, ttlMs: 0 }).catch(() => {});
    });
  }

  if (gitPullStatusTimer) return;
  gitPullStatusTimer = window.setInterval(() => {
    if (!document.hidden) refreshGitPullStatus({ ttlMs: 0 }).catch(() => {});
  }, GIT_PULL_STATUS_CLIENT_INTERVAL_MS);
}

function getToolCommandPreview(action, payload = {}) {
  switch (action) {
    case "shell_cmd": return String(payload.cmd || "").trim() || "command";
    case "git_pull": return "git pull";
    case "git_sync": return "git sync";
    case "git_reset": return payload.mode === "local" ? "git reset --hard HEAD" : `git reset --${payload.mode || "hard"} ${payload.target || "HEAD"}`.trim();
    case "git_checkout": return `git checkout ${payload.branch || ""}`.trim();
    case "git_log": return "git log";
    case "git_branch_list": return "change branch";
    case "git_remote_set": return "change repository";
    case "git_remote_add": return `git remote add/set-url ${payload.name || ""}`.trim();
    case "send_tmux_log": return "capture tmux";
    case "server_tmux_log": return "send tmux";
    case "delete_all_videos": return "delete all videos";
    case "delete_all_logs": return "delete all logs";
    case "rebuild_all": return "rebuild all";
    case "backup_settings": return "backup settings";
    case "reboot": return "reboot";
    case "git_reset_repo_preview": return "git ls-remote --heads";
    case "git_reset_repo_fetch": return "reset repo (fetch)";
    case "git_reset_repo_checkout": return `reset repo (checkout ${payload.branch || "unknown"})`;
    case "reset_calib": return "reset calib";
    default: return action;
  }
}

let toolsMetaStatusText = "";
let toolsMetaInfoText = "";
let toolsMetaInfoDialogText = "";

function getAvailableWebLanguages() {
  const registry = window.CarrotTranslations || {};
  const allowed = window.CARROT_WEB_LANGUAGE_CODES || ["ko", "en", "zh"];
  const rawOrder = Array.isArray(registry.order) ? registry.order : allowed;
  const order = [...new Set([...rawOrder, ...allowed])].filter((lang) => allowed.includes(lang));
  return order
    .map((lang) => {
      const pack = registry.getPack?.(lang) || registry.packs?.[lang] || {};
      const strings = UI_STRINGS?.[lang];
      if (!strings) return null;
      return {
        lang,
        name: pack.name || lang.toUpperCase(),
        nativeName: pack.nativeName || pack.name || lang.toUpperCase(),
        shortName: pack.shortName || lang.toUpperCase(),
      };
    })
    .filter(Boolean);
}

async function openToolsLanguageDialog() {
  const languages = getAvailableWebLanguages();
  const current = languages.find((item) => item.lang === LANG) || languages[0];
  const currentLabel = current?.name || LANG.toUpperCase();
  const selected = await openAppDialog({
    mode: "choice",
    title: getUIText("language", "Language"),
    message: `${getUIText("current_language", "Current language")}: ${currentLabel}`,
    choiceLayout: "list",
    choices: languages.map((item) => ({
      label: item.name,
      value: item.lang,
      selected: item.lang === LANG,
    })),
  });
  if (selected && selected !== LANG && typeof setWebLanguage === "function") {
    await Promise.resolve(setWebLanguage(selected));
  }
}

function parseToolsMetaTimestamp(value) {
  const raw = String(value || "").replace(/['"]/g, "").trim();
  if (!raw) return NaN;

  if (/^\d+$/.test(raw)) {
    const n = Number(raw);
    return raw.length >= 13 ? n : n * 1000;
  }
  const parts = raw.split(" ");
  if (parts.length > 1 && /^\d{10,}$/.test(parts[0])) {
    const n = Number(parts[0]);
    if (Number.isFinite(n)) return n * 1000;
  }
  const ts = Date.parse(raw);
  return Number.isFinite(ts) ? ts : NaN;
}

// Relative "last git pull" label for the tools header. The absolute timestamp
// stays available through formatToolsMetaDateTime (tooltip / device info).
function formatToolsMetaAgo(value) {
  const ts = parseToolsMetaTimestamp(value);
  if (!Number.isFinite(ts)) return "";
  const secs = Math.max(0, Math.floor((Date.now() - ts) / 1000));
  const d = Math.floor(secs / 86400);
  const h = Math.floor((secs % 86400) / 3600);
  const m = Math.floor((secs % 3600) / 60);
  const s = secs % 60;
  if (d > 0) return getUIText("update_ago_days", "{d}d {h}h ago", { d, h });
  if (h > 0) return getUIText("update_ago_hours", "{h}h {m}m ago", { h, m });
  if (m > 0) return getUIText("update_ago_minutes", "{m}m {s}s ago", { m, s });
  if (s > 0) return getUIText("update_ago_seconds", "{s}s ago", { s });
  return getUIText("update_ago_now", "just now");
}

function syncToolsUpdateAgo() {
  const el = document.getElementById("toolsUpdateAgo");
  if (!el) return;
  const ago = formatToolsMetaAgo(toolsMetaLastValues?.GitPullTime);
  el.textContent = ago ? `${getUIText("update_ago_label", "Updated")} ${ago}` : "";
  el.hidden = !ago;
}

async function refreshToolsStorage() {
  const el = document.getElementById("toolsStorage");
  if (!el) return;
  try {
    const { free, total, sizes } = await getJson("/api/tools/storage");
    if (!Number.isFinite(free) || !Number.isFinite(total) || total <= 0 || free < 0 || free > total) throw Error();
    const percent = free * 100 / total;
    const unitButton = el.querySelector("#storageUnit");
    const format = bytes => {
      const unit = unitButton.dataset.unit || "GiB";
      const amount = (bytes / (unit === "GiB" ? 2 ** 30 : 1e9)).toFixed(1);
      return (bytes > 0 && amount === "0.0" ? "<0.1" : amount) + " " + unit;
    };
    const renderUnits = () => {
      const next = unitButton.dataset.unit === "GB" ? "GiB" : "GB";
      unitButton.textContent = "⇄ " + next;
      unitButton.setAttribute("aria-label", getUIText("storage_switch", "Switch to") + " " + next);
      el.querySelector("strong").textContent = format(free) + " " + getUIText("storage_free", "free");
      el.querySelector(".storage-line span").textContent = getUIText("storage_total", "Total") + " " + format(total);
      for (const value of el.querySelectorAll("b[data-bytes]")) value.textContent = format(Number(value.dataset.bytes));
    };
    unitButton.onclick = () => {
      unitButton.dataset.unit = unitButton.dataset.unit === "GB" ? "GiB" : "GB";
      renderUnits();
    };
    const track = el.querySelector(".storage-track"), legend = el.querySelector(".storage-legend");
    track.replaceChildren();
    legend.replaceChildren();
    const parts = [
      ["software", "Software", "#65cddf"], ["carrot", "Carrot data", "#ec8999"],
      ["logs", "Logs", "#78afff"], ["video", "Drive video", "#bb9afa"],
      ["screen", "Screen recordings", "#efae60"], ["other", "Other", "#69d5ae"], ["free", "Free", "#484f59"],
    ];
    let remaining = total - free;
    for (const [key, label, color] of parts) {
      const bytes = key === "free" ? free : key === "other" ? remaining : Math.min(remaining, sizes[key]);
      if (!Number.isFinite(bytes) || bytes < 0) throw Error();
      remaining -= bytes;
      const segment = document.createElement("div");
      segment.style.width = `${bytes * 100 / total}%`;
      segment.style.setProperty("--swatch", color);
      track.append(segment);
      if (key === "free") {
        segment.className = "storage-free";
        if (percent >= 18) segment.textContent = Math.round(percent) + "%";
        continue;
      }
      const item = document.createElement("span"), value = document.createElement("b");
      item.style.setProperty("--swatch", color);
      item.textContent = getUIText("storage_" + key, label);
      value.dataset.bytes = bytes;
      item.append(value);
      legend.append(item);
    }
    renderUnits();
    el.hidden = false;
  } catch {
    el.hidden = true;
  }
}

function ensureToolsUpdateAgoTicker() {
  if (toolsUpdateAgoTimer) return;
  toolsUpdateAgoTimer = window.setInterval(() => {
    syncToolsUpdateAgo();
    if (!document.hidden && CURRENT_PAGE === "tools") refreshToolsStorage();
  }, 10000);
}

function renderToolsMeta() {
  const meta = document.getElementById("toolsMeta");
  if (!meta) return;
  meta.textContent = "";

  const statusEl = document.createElement("span");
  statusEl.className = "tools-meta__status";
  statusEl.setAttribute("role", "button");
  statusEl.setAttribute("tabindex", "0");
  statusEl.setAttribute("aria-expanded", document.getElementById("pageTools")?.classList.contains("tools-log-expanded") ? "true" : "false");
  statusEl.setAttribute("aria-label", getUIText("toggle_log_panel", "Expand or collapse log panel"));
  const unreadCount = Math.max(0, Number(window.CarrotToolsNotifications?.unreadCount?.() || 0));
  statusEl.classList.toggle("has-unread", unreadCount > 0);
  statusEl.dataset.unreadCount = unreadCount > 0 ? String(unreadCount) : "";
  const track = document.createElement("span");
  track.className = "tools-meta__statusTrack";
  track.textContent = toolsMetaStatusText || "-";
  statusEl.appendChild(track);
  window.CarrotToolsNotifications?.bindStatusGesture?.(statusEl, {
    setExpanded: setToolsLogExpanded,
  });
  statusEl.addEventListener("click", () => {
    const page = document.getElementById("pageTools");
    setToolsLogExpanded(!page?.classList.contains("tools-log-expanded"));
  });
  statusEl.addEventListener("keydown", (event) => {
    if (event.key !== "Enter" && event.key !== " ") return;
    event.preventDefault();
    const page = document.getElementById("pageTools");
    setToolsLogExpanded(!page?.classList.contains("tools-log-expanded"));
  });
  // The last-update time keeps the left slot (the log-title spot) so it is
  // always visible, even when the status text next to it has to truncate.
  const agoEl = document.createElement("span");
  agoEl.id = "toolsUpdateAgo";
  agoEl.className = "tools-meta__update";
  agoEl.title = formatToolsMetaDateTime(toolsMetaLastValues?.GitPullTime) || "";
  meta.appendChild(agoEl);

  meta.appendChild(statusEl);
  syncToolsUpdateAgo();
  if (!meta.dataset.metaTapBound) {
    meta.dataset.metaTapBound = "1";
    meta.addEventListener("click", (event) => {
      if (event.target !== meta) return;
      const page = document.getElementById("pageTools");
      setToolsLogExpanded(!page?.classList.contains("tools-log-expanded"));
    });
  }
  ensureToolsUpdateAgoTicker();
  requestToolsMetaTickerSync();
}

function renderToolsShortcuts() {
  const actionRoot = document.getElementById("toolsPrimaryActions");
  actionRoot?.setAttribute("aria-label", getUIText("tools_shortcuts", "Tools shortcuts"));
}

function toolsMetaSet(s) {
  toolsMetaStatusText = String(s || "");
  renderToolsMeta();
}

function buildToolsMetaInfo(values = {}) {
  const branch = String(values.GitBranch || "").trim();
  const commit = String(values.GitCommit || "").trim();
  const dongleId = String(values.DongleId || "").trim();
  const serial = String(values.HardwareSerial || "").trim();
  const parts = [];
  if (branch) parts.push(branch);
  if (commit) parts.push(commit.slice(0, 7));
  if (dongleId) parts.push(dongleId);
  if (serial) parts.push(serial);
  return parts.join("  ·  ");
}

function formatToolsMetaDate(value) {
  let raw = String(value || "").replace(/['"]/g, "").trim();
  if (!raw) return "";

  // Support "1730000000 2024-10-27..."
  const parts = raw.split(" ");
  if (parts.length > 1 && /^\d{10,}$/.test(parts[0])) {
    const d = new Date(parseInt(parts[0], 10) * 1000);
    if (!isNaN(d)) return `${d.getFullYear()}.${String(d.getMonth() + 1).padStart(2, "0")}.${String(d.getDate()).padStart(2, "0")}`;
  }

  const m = raw.match(/^(\d{4})[-./](\d{2})[-./](\d{2})/);
  if (m) return `${m[1]}.${m[2]}.${m[3]}`;
  const ts = Date.parse(raw);
  if (!Number.isFinite(ts)) return "";
  const d = new Date(ts);
  const yyyy = d.getFullYear();
  const mm = String(d.getMonth() + 1).padStart(2, "0");
  const dd = String(d.getDate()).padStart(2, "0");
  return `${yyyy}.${mm}.${dd}`;
}

function formatToolsMetaDateTime(value) {
  const raw = String(value || "").trim();
  if (!raw) return "";

  let ms = NaN;
  if (/^\d+$/.test(raw)) {
    const num = Number(raw);
    if (Number.isFinite(num)) ms = raw.length >= 13 ? num : num * 1000;
  } else {
    ms = Date.parse(raw);
  }
  if (!Number.isFinite(ms)) return "";

  const d = new Date(ms);
  const yyyy = d.getFullYear();
  const mm = String(d.getMonth() + 1).padStart(2, "0");
  const dd = String(d.getDate()).padStart(2, "0");
  const hh = String(d.getHours()).padStart(2, "0");
  const min = String(d.getMinutes()).padStart(2, "0");
  const ss = String(d.getSeconds()).padStart(2, "0");
  return `${yyyy}.${mm}.${dd} ${hh}:${min}:${ss}`;
}

function buildToolsMetaInfoDialog(values = {}) {
  const branch = String(values.GitBranch || "").trim();
  const commit = String(values.GitCommit || "").trim();
  const commitDate = formatToolsMetaDate(values.GitCommitDate);
  const dongleId = String(values.DongleId || "").trim();
  const serial = String(values.HardwareSerial || "").trim();
  const gitPullTime = formatToolsMetaDateTime(values.GitPullTime);
  const labels = {
    branch: getUIText("branch", "Branch"),
    commit: getUIText("commit", "Commit"),
    deviceType: getUIText("device_type", "Device"),
    dongle: getUIText("dongle_id", "Dongle ID"),
    serial: getUIText("serial", "Serial"),
    gitPull: getUIText("recent_update", "Recent update"),
    position: getUIText("position", "Position"),
  };
  const htmlEscape = typeof escapeHtml === "function"
    ? escapeHtml
    : (value) => String(value)
      .replaceAll("&", "&amp;")
      .replaceAll("<", "&lt;")
      .replaceAll(">", "&gt;")
      .replaceAll('"', "&quot;")
      .replaceAll("'", "&#039;");
  const lines = [];
  const remote = String(values.GitRemote || "").trim();
  const shortRemote = remote ? remote.replace(/^https?:\/\/[^/]+\//, "").replace(/\.git$/, "") : "";
  const branchText = branch + (shortRemote ? ` (${shortRemote})` : "");
  if (branchText) lines.push(`<div class="app-dialog__metaLine">${htmlEscape(labels.branch)}: ${htmlEscape(branchText)}</div>`);
  if (commit) {
    const commitText = `${commit.slice(0, 7)}${commitDate ? ` (${commitDate})` : ""}`;
    lines.push(`<div class="app-dialog__metaLine">${htmlEscape(labels.commit)}: ${htmlEscape(commitText)}</div>`);
  }

  if (dongleId) lines.push(`<div class="app-dialog__metaLine">${htmlEscape(labels.dongle)}: ${htmlEscape(dongleId)}</div>`);
  if (serial) lines.push(`<div class="app-dialog__metaLine">${htmlEscape(labels.serial)}: ${htmlEscape(serial)}</div>`);
  const position = String(values.DevicePosition || "").trim();
  lines.push(`<div class="app-dialog__metaLine">${htmlEscape(labels.position)}: ${htmlEscape(position)}</div>`);
  if (gitPullTime) {
    lines.push(`<div class="app-dialog__metaSubtle">${htmlEscape(labels.gitPull)}: ${htmlEscape(gitPullTime)}</div>`);
  }
  return `<div class="app-dialog__metaList" id="toolsMetaListContent">${lines.join("")}</div>`;
}

function buildToolsMetaPlainText(values = {}) {
  const branch = String(values.GitBranch || "").trim();
  const commit = String(values.GitCommit || "").trim();
  const commitDate = formatToolsMetaDate(values.GitCommitDate);
  const dongleId = String(values.DongleId || "").trim();
  const serial = String(values.HardwareSerial || "").trim();
  const gitPullTime = formatToolsMetaDateTime(values.GitPullTime);
  const remote = String(values.GitRemote || "").trim();
  const shortRemote = remote ? remote.replace(/^https?:\/\/[^/]+\//, "").replace(/\.git$/, "") : "";
  const branchText = branch + (shortRemote ? ` (${shortRemote})` : "");
  const position = String(values.DevicePosition || "").trim();
  const lines = [];
  if (branchText) lines.push(`Branch: ${branchText}`);
  if (commit) lines.push(`Commit: ${commit.slice(0, 7)}${commitDate ? ` (${commitDate})` : ""}`);
  if (dongleId) lines.push(`DongleID: ${dongleId}`);
  if (serial) lines.push(`Serial: ${serial}`);
  if (position) lines.push(`Position: ${position}`);
  if (gitPullTime) lines.push(`Updated: ${gitPullTime}`);
  return lines.join("\n");
}

function syncToolsMetaStatusLocale() {
  const current = String(toolsMetaStatusText || "").trim();
  if (!current) return;

  const langOrder = window.CarrotTranslations?.order || ["ko", "en", "zh"];
  const readyVariants = langOrder
    .map((langKey) => UI_STRINGS[langKey]?.ready || "Ready")
    .filter(Boolean);
  if (readyVariants.includes(current)) {
    toolsMetaStatusText = getUIText("ready", "Ready");
  }
}

function rerenderPageLangUi() {
  syncToolsMetaStatusLocale();
  renderToolsMeta();
  renderToolsShortcuts();
  refreshToolsStorage();
  globalThis.CarrotEgpuModel?.render?.();
  refreshToolsMetaInfo().catch(() => {});
  if (CURRENT_PAGE === "logs") {
    globalThis.CarrotLogsRuntime?.dashcam.render?.({ animate: false });
    globalThis.CarrotLogsRuntime?.screenrecord.render?.({ animate: false });
  }

  const terminalMetaEl = document.getElementById("terminalMeta");
  if (!terminalMetaEl) return;

  const current = String(terminalMetaEl.textContent || "").trim();
  const terminalStates = [
    ["connecting", "connecting..."],
    ["connected", "connected"],
    ["reconnecting", "reconnecting..."],
    ["terminal_ready", "tmux ready"],
    ["terminal_disconnected", "disconnected"],
    ["terminal_unavailable", "terminal unavailable"],
    ["terminal_offline", "terminal offline"],
  ];

  const langOrder = window.CarrotTranslations?.order || ["ko", "en", "zh"];
  for (const [key, fallback] of terminalStates) {
    const variants = langOrder
      .map((langKey) => UI_STRINGS[langKey]?.[key] || fallback)
      .filter(Boolean);
    if (variants.includes(current)) {
      terminalMetaEl.textContent = getUIText(key, fallback);
      break;
    }
  }
}

async function refreshToolsMetaInfo(options = {}) {
  const force = options.force === true;
  const silent = options.silent === true;
  const ttlMs = Number.isFinite(options.ttlMs) ? options.ttlMs : PAGE_DATA_TTL_MS;
  if (typeof bulkGet !== "function") return;
  if (!force && toolsMetaLoadPromise) return toolsMetaLoadPromise;
  if (!force && hasFreshPageData(toolsMetaLoadedAt, ttlMs)) {
    if (!silent || CURRENT_PAGE === "tools") renderToolsMeta();
    return {
      text: toolsMetaInfoText,
      dialog: toolsMetaInfoDialogText,
    };
  }

  toolsMetaLoadPromise = (async () => {
    const values = await bulkGet(["GitBranch", "GitCommit", "GitCommitDate", "GitRemote", "DeviceType", "DongleId", "HardwareSerial", "GitPullTime", "DevicePosition"]);
    toolsMetaInfoText = buildToolsMetaInfo(values);
    toolsMetaInfoDialogText = buildToolsMetaInfoDialog(values);
    toolsMetaLoadedAt = Date.now();
    toolsMetaLastValues = values;
    if (!silent || CURRENT_PAGE === "tools") renderToolsMeta();
    return values;
  })().finally(() => {
    toolsMetaLoadPromise = null;
  });

  return toolsMetaLoadPromise;
}

async function syncDeviceLanguageOnce() {
  if (typeof bulkGet !== "function" || typeof setParam !== "function") return;
  try {
    const SYNC_KEY = "carrot_device_lang_synced";
    if (localStorage.getItem(SYNC_KEY) === "1") return;

    const values = await bulkGet(["LanguageSetting"]);
    const currentLang = String(values["LanguageSetting"] || "").trim();

    // Map browser language → web language code (ko/en/zh only)
    const browserLang = (navigator.language || navigator.userLanguage || "en").toLowerCase();
    const webLang = normalizeLangCode(browserLang); // returns "ko" | "en" | "zh" | ""

    // Map web language → device language code
    const WEB_TO_DEVICE = { ko: "main_ko", en: "main_en", zh: "main_zh-CHS" };
    if (browserLang.startsWith("zh") && (browserLang.includes("tw") || browserLang.includes("hk"))) {
      WEB_TO_DEVICE.zh = "main_zh-CHT";
    }

    // Only sync if browser language has BOTH a web pack AND a device translation
    const deviceCodes = (window.CarrotDeviceLanguageOptions || []).map((o) => o.code);
    let targetParam = "main_en"; // default fallback
    if (webLang && WEB_TO_DEVICE[webLang] && deviceCodes.includes(WEB_TO_DEVICE[webLang])) {
      targetParam = WEB_TO_DEVICE[webLang];
    }

    if (currentLang !== targetParam) {
      await setParam("LanguageSetting", targetParam);
      localStorage.setItem(SYNC_KEY, "1");
      // show notification after a short delay so the page finishes loading
      setTimeout(() => {
        openAppDialog({
          mode: "alert",
          title: getUIText("device_lang", "Device Language"),
          message: getUIText("device_lang_changed", "Device language has been changed.\nPlease reboot the device to apply."),
        });
      }, 800);
      return;
    }
    localStorage.setItem(SYNC_KEY, "1");
  } catch (e) {
    console.log("Language sync failed:", e);
  }
}

function runUiWarmup() {
  return Promise.allSettled([
    loadCurrentCar({ resetRetry: false, ttlMs: PAGE_DATA_TTL_MS }),
    loadRecordState({ ttlMs: PAGE_DATA_TTL_MS }),
    refreshToolsMetaInfo({ silent: true, ttlMs: PAGE_DATA_TTL_MS }),
    refreshGitPullStatus({ ttlMs: 600000 }),
    typeof updateQuickLink === "function" ? updateQuickLink({ silent: true, ttlMs: PAGE_DATA_TTL_MS }) : Promise.resolve(),
    ensureCarsLoaded(),
  ]);
}

function scheduleUiWarmup(delay = 140) {
  if (uiWarmupTimer) return;
  uiWarmupTimer = window.setTimeout(() => {
    uiWarmupTimer = null;
    requestIdleTask(() => {
      runUiWarmup().catch(() => {});
    });
  }, Math.max(0, delay));
}

if (document.readyState === "complete") {
  scheduleUiWarmup(120);
  startGitPullStatusPolling();
} else {
  window.addEventListener("load", () => {
    scheduleUiWarmup(120);
    startGitPullStatusPolling();
  }, { once: true });
}

window.addEventListener("resize", requestToolsMetaTickerSync, { passive: true });

function toolsProgressSet(percent = null, opts = {}) {
  const host = document.getElementById("toolsProgress");
  const bar = document.getElementById("toolsProgressBar");
  if (!host || !bar) return;

  const active = opts.active !== false;
  const indeterminate = Boolean(opts.indeterminate);
  if (!active) {
    host.hidden = false;
    host.setAttribute("aria-hidden", "false");
    host.classList.remove("is-indeterminate");
    bar.style.width = "0%";
    return;
  }

  host.hidden = false;
  host.setAttribute("aria-hidden", "false");
  host.classList.toggle("is-indeterminate", indeterminate);

  const hasPercent = Number.isFinite(percent);
  const safePercent = hasPercent ? Math.max(4, Math.min(100, Number(percent))) : 28;
  bar.style.width = `${safePercent}%`;
}

let activeToolRunToken = 0;
let toolsRunQueueTail = Promise.resolve();
let toolsRunQueueLength = 0;

function updateToolsRunningState(labels, snapshot) {
  const message = String(snapshot?.message || labels.running || "");
  const stepCurrent = Number(snapshot?.step_current || 0);
  const stepTotal = Number(snapshot?.step_total || 0);
  const progressValue = Number(snapshot?.progress);
  const hasProgress = Number.isFinite(progressValue) && progressValue > 0;

  let metaText = message || labels.running;
  if (hasProgress && progressValue < 100) {
    metaText = `${metaText} · ${Math.round(progressValue)}%`;
  } else if (stepTotal > 1 && stepCurrent > 0) {
    metaText = `${metaText} · ${stepCurrent}/${stepTotal}`;
  }

  toolsMetaSet(metaText);
  toolsProgressSet(hasProgress ? progressValue : null, {
    active: true,
    indeterminate: !hasProgress || progressValue >= 100,
  });
}

async function runTool(action, payload) {
  const queuedAhead = toolsRunQueueLength;
  toolsRunQueueLength += 1;
  const runQueued = async () => {
    if (queuedAhead > 0) {
      const commandPreview = getToolCommandPreview(action, payload || {});
      toolsMetaSet(getUIText("tool_queued", "Queued..."));
      toolsLogNotice(getUIText("tool_queued_detail", "Queued: {command}", { command: commandPreview }), { label: "queue" });
    }
    try {
      return await runToolNow(action, payload);
    } finally {
      toolsRunQueueLength = Math.max(0, toolsRunQueueLength - 1);
    }
  };
  const queuedRun = toolsRunQueueTail.catch(() => {}).then(runQueued);
  toolsRunQueueTail = queuedRun.catch(() => {});
  return queuedRun;
}

async function runToolNow(action, payload) {
  const labels = getActionLabel(action);
  const runToken = ++activeToolRunToken;
  const commandPreview = getToolCommandPreview(action, payload || {});
  const activityId = typeof beginAppActivity === "function"
    ? beginAppActivity("tools", labels.running || commandPreview)
    : null;

  try {
    toolsMetaSet(labels.running);
    toolsProgressSet(null, { active: true, indeterminate: true });

    const started = await postJson("/api/tools/start", { action, ...(payload || {}) });
    const jobId = started.job_id;
    const now = Date.now() / 1000;
    upsertToolNotificationJob({
      id: jobId,
      action,
      payload: payload || {},
      status: "running",
      log: "",
      progress: 0,
      message: labels.running,
      created_at: now,
      updated_at: now,
    });
    renderToolsOut();
    pulseToolsLogPanel();
    let snapshot = null;

    while (runToken === activeToolRunToken) {
      snapshot = await getJson(`/api/tools/job?id=${encodeURIComponent(jobId)}`);
      upsertToolNotificationJob(snapshot);
      renderToolsOut();
      pulseToolsLogPanel();

      if (!snapshot.done) {
        updateToolsRunningState(labels, snapshot);
        await waitMs(320);
        continue;
      }

      const result = snapshot.result || snapshot;
      if (!result.ok) {
        const errMsg = friendlyError(result) || result.error || snapshot.error || labels.failed;
        toolsMetaSet(labels.failed);
        toolsProgressSet(null, { active: false });
        refreshToolsNotificationJobs().catch(() => {});
        throw new Error(errMsg);
      }

      toolsMetaSet(labels.done);
      toolsProgressSet(100, { active: true, indeterminate: false });
      refreshToolsNotificationJobs().catch(() => {});
      window.setTimeout(() => {
        if (activeToolRunToken === runToken) toolsProgressSet(null, { active: false });
      }, 900);
      return result;
    }

    throw new Error("tool run cancelled");
  } finally {
    if (activityId && typeof endAppActivity === "function") endAppActivity(activityId);
  }
}

function didGitPullUpdate(result) {
  const body = normalizeToolsOutText(result?.out || result?.log || "");
  if (!body) return false;
  const lower = body.toLowerCase();
  if (lower.includes("already up to date") || lower.includes("already up-to-date")) {
    return false;
  }
  return (
    lower.includes("fast-forward") ||
    lower.includes("merge made by") ||
    lower.includes("updating ") ||
    /[0-9]+\s+files?\s+changed/.test(lower) ||
    lower.includes("create mode ") ||
    lower.includes("delete mode ") ||
    lower.includes("rewrite ")
  );
}

async function confirmText(msg, placeholder = "") {
  const v = await appPrompt(msg, {
    title: UI_STRINGS[LANG].input_title || "Input",
    defaultValue: placeholder,
    placeholder,
  });
  if (v === null) return null;
  return String(v).trim();
}

function showError(action, error) {
  const labels = getActionLabel(action);
  const title = labels.failed;
  const msg = (typeof error === "object" && error.message) ? error.message : String(error);
  toolsMetaSet(title);
  toolsProgressSet(null, { active: false });
  const hasServerFailure = toolsNotificationJobs.some((job) => (
    String(job?.action || "") === String(action || "") &&
    String(job?.status || "") === "failed" &&
    Date.now() / 1000 - toolJobTimestamp(job) < 30
  ));
  if (hasServerFailure) {
    renderToolsOut();
    pulseToolsLogPanel();
    return;
  }
  toolsLogNotice(msg, { label: action, meta: false });
}

function initToolsPage() {
  const bindOnce = (id, fn) => {
    const el = document.getElementById(id);
    if (!el || el.dataset.bound === "1") return;
    el.dataset.bound = "1";
    el.onclick = fn;
  };

  const bindNodeOnce = (node, key, fn, eventName = "click") => {
    if (!node || node.dataset[key] === "1") return;
    node.dataset[key] = "1";
    node.addEventListener(eventName, fn);
  };

  const initToolsGroups = () => {
    const groups = Array.from(document.querySelectorAll("#pageTools .tools-group"));
    const applyToolsStagger = () => {
      const items = Array.from(document.querySelectorAll(
        "#pageTools .tools-scroll-stack > .row-wrap:first-child, #pageTools .tools-group, #pageTools .tools-group.is-open .tools-group__bodyInner > *"
      )).filter((node) => !node.hidden && !node.classList.contains("hidden"));
      items.forEach((node, index) => {
        node.classList.add("ui-stagger-item");
        node.style.setProperty("--i", String(index));
      });
    };

    groups.forEach((group) => {
      const toggle = group.querySelector(".tools-group__toggle");
      const body = group.querySelector(".tools-group__body");
      if (!toggle || !body) return;

      const groupName = group.dataset.toolsGroup;
      const savedState = localStorage.getItem("tools_group_" + groupName);
      const shouldOpen = savedState !== null ? savedState === "true" : true;

      // Open/close is driven by the .is-open class so the body can animate its
      // height (grid-template-rows 1fr↔0fr). Using `hidden` (display:none) would
      // break the transition, so it is no longer toggled here.
      group.classList.toggle("is-open", shouldOpen);
      toggle.setAttribute("aria-expanded", shouldOpen ? "true" : "false");

      bindNodeOnce(toggle, "toolsGroupToggle", () => {
        const nextOpen = !group.classList.contains("is-open");
        // One-shot fold (same pattern as the settings profile section): reset
        // motion state, commit a baseline reflow, flip the static state, then
        // play the motion class and clear it after the run for a clean finish.
        group.classList.remove("is-expanding", "is-collapsing");
        if (group.__toolsGroupMotionTimer) clearTimeout(group.__toolsGroupMotionTimer);
        void group.offsetWidth;
        group.classList.toggle("is-open", nextOpen);
        group.classList.add(nextOpen ? "is-expanding" : "is-collapsing");
        toggle.setAttribute("aria-expanded", nextOpen ? "true" : "false");
        localStorage.setItem("tools_group_" + groupName, nextOpen ? "true" : "false");
        group.__toolsGroupMotionTimer = window.setTimeout(() => {
          group.classList.remove("is-expanding", "is-collapsing");
          group.__toolsGroupMotionTimer = null;
        }, 280);
      });
    });
    applyToolsStagger();
  };

  const initToolsLogPanel = () => {
    bindToolsLogHistoryDismiss();
    const out = document.getElementById("toolsOut");
    if (out && out.dataset.toolsLogBound !== "1") {
      out.dataset.toolsLogBound = "1";
      out.setAttribute("aria-expanded", "false");
    }

    const dock = document.querySelector("#pageTools .tools-console-dock");
    if (dock && dock.dataset.toolsLogDismissBound !== "1") {
      dock.dataset.toolsLogDismissBound = "1";
      dock.addEventListener("click", (event) => {
        if (event.target === dock) setToolsLogExpanded(false);
      });
    }
    window.CarrotToolsNotifications?.bindPanelDrag?.(dock, {
      setExpanded: setToolsLogExpanded,
    });

    if (document.body?.dataset.toolsLogEscBound !== "1") {
      document.body.dataset.toolsLogEscBound = "1";
      document.addEventListener("keydown", (event) => {
        if (event.key === "Escape") setToolsLogExpanded(false);
      });
    }
    renderToolsOut();
    refreshToolsNotificationJobs().catch(() => {});
  };

  const runSystemCommand = async () => {
    const inp = document.getElementById("sysCmdInput");
    const cmd = (inp?.value || "").trim();
    if (!cmd) return;

    try {
      await runTool("shell_cmd", { cmd });
    } catch (e) {
      showError("shell_cmd", e);
    }
  };

  toolsMetaSet(getUIText("ready", "Ready"));
  renderToolsShortcuts();
  refreshToolsStorage();
  toolsProgressSet(null, { active: false });
  refreshToolsMetaInfo().catch(() => {});
  refreshGitPullStatus({ force: true }).catch(() => {});
  initToolsGroups();
  initToolsLogPanel();
  globalThis.CarrotEgpuModel?.init?.();
  globalThis.CarrotBluetooth?.init?.();

  bindOnce("btnToolsCarSelect", () => {
    if (typeof window.openCarPickerFlow === "function") window.openCarPickerFlow();
    else if (typeof showPage === "function") showPage("car", true);
  });

  bindOnce("btnToolsLanguage", () => {
    openToolsLanguageDialog().catch((e) => showError("language", e));
  });

  bindOnce("btnToolsWebSettings", () => {
    if (typeof openWebSettingsDialog === "function") openWebSettingsDialog();
  });
  bindOnce("btnToolsAssistant", openAssistantDialog);

  bindOnce("btnDeviceInfo", async () => {
    let values = toolsMetaLastValues || {};
    try {
      if (!toolsMetaLastValues && !toolsMetaLoadPromise) {
        await refreshToolsMetaInfo({ ttlMs: 3600000 });
      }
      values = toolsMetaLoadPromise ? await toolsMetaLoadPromise : toolsMetaLastValues || {};
    } catch (e) {}
    const legacy = legacyToolsDeviceInfo(values);
    let info = legacy;
    try {
      const payload = await getJson("/api/tools/device_info");
      if (payload?.ok && payload.info) info = payload.info;
    } catch (e) {}
    const dialog = buildToolsDeviceInfoDialog(info);
    appAlert("", {
      title: dialog.title,
      html: true,
      messageHtml: dialog.html,
      copyText: dialog.supportCopyText,
      copyLabel: getUIText("copy", "Copy"),
      hideTitle: true,
      dialogLabel: dialog.title,
      variant: "tools-device-info",
    });
    bindToolsDeviceInfoCopy(document, dialog.imeiCopyText);
  });

  bindOnce("btnGitPull", async () => {
    try {
      const result = await runTool("git_pull");
      await refreshToolsMetaInfo();
      await refreshGitPullStatus({ force: true });
      if (!didGitPullUpdate(result)) return;
      if (await appConfirm(UI_STRINGS[LANG].confirm_reboot || "Reboot now?", {
        title: UI_STRINGS[LANG].reboot || "Reboot",
      })) {
        await runTool("reboot");
      }
    } catch (e) {
      showError("git_pull", e);
    }
  });

  bindOnce("btnGitSync", async () => {
    if (!await appConfirm(UI_STRINGS[LANG].git_sync_confirm || "Run git sync?", { title: "git sync" })) return;
    try {
      await runTool("git_sync");
      await refreshGitPullStatus({ force: true });
    } catch (e) {
      showError("git_sync", e);
    }
  });

  async function runGitResetMode(mode) {
    const safeMode = String(mode || "hard").trim().toLowerCase();
    const local = safeMode === "local";
    const title = local ? getUIText("git_local_restore", "Restore current files offline") : `git reset --${safeMode}`;
    const message = local
      ? getUIText("git_local_restore_confirm", "Discard staged and tracked file changes at the current commit without connecting to the server?")
      : UI_STRINGS[LANG].git_reset_confirm || "Run git reset?";
    if (!await appConfirm(`${message}\n\nHEAD`, { title, danger: local || safeMode === "hard" })) return;
    try {
      await runTool("git_reset", { mode: safeMode, target: "HEAD" });
    } catch (e) {
      showError("git_reset", e);
    }
  }

  bindOnce("btnGitReset", async () => {
    const mode = await openAppDialog({
      mode: "choice",
      title: "git reset",
      message: getUIText("git_reset_head_prompt", "Select reset mode based on HEAD."),
      cancelLabel: UI_STRINGS[LANG].cancel || "Cancel",
      choices: [
        { label: getUIText("git_local_restore", "Restore current files offline"), value: "local", danger: true },
        { label: "reset hard", value: "hard", danger: true },
        { label: "reset mixed", value: "mixed" },
        { label: "reset soft", value: "soft" },
      ],
    });
    if (!mode) return;
    await runGitResetMode(mode);
  });

  bindOnce("btnGitBranch", async () => {
    await loadBranchesAndShow();
  });

  bindOnce("btnGitLog", async () => {
    try {
      // 1. 터미널 출력
      await runTool("git_log", { count: 20 });

      // 2. 팝업 UI 표시를 위한 데이터 다시 로드
      const res = await postJson("/api/tools", { action: "git_log", count: 20 });
      if (!res.ok) throw new Error(res.error || "Failed to load git log");
      const commits = res.commits || [];
      const currentCommit = res.current_commit || "";
      if (!commits.length) {
        toolsLogNotice("No commits found", { label: "git_log" });
        return;
      }

      const selected = await openAppDialog({
        mode: "choice",
        title: "git log",
        message: getUIText("git_log_checkout_prompt", "Select commit to checkout"),
        cancelLabel: UI_STRINGS[LANG].cancel || "Cancel",
        choices: commits.map(c => {
          const isCurrent = currentCommit && c.hash.startsWith(currentCommit);
          const badgeHtml = isCurrent
            ? ` <span class="app-branch-picker__badge">${getUIText("branch_current", "Current")}</span>`
            : "";
          return {
            labelHtml: `<span class="app-branch-picker__label"><span style="color:#4caf50;font-weight:700;font-family:monospace;margin-right:8px;">${escapeHtml(c.hash)}</span>${escapeHtml(c.message)}</span>${badgeHtml}`,
            value: c.hash,
            className: isCurrent ? "is-current" : "",
          };
        }),
      });
      if (!selected) return;

      const confirmMsg = `${getUIText("git_log_checkout_confirm", "Checkout this commit?")}\n\n${selected}`;
      if (!await appConfirm(confirmMsg, { title: "git checkout" })) return;

      const resetRes = await postJson("/api/tools", { action: "git_reset", mode: "hard", target: selected });
      if (!resetRes.ok) throw new Error(resetRes.error || "Reset failed");
      
      toolsLogNotice(getUIText("git_log_checkout_done", "Checkout complete"), { label: "git_log" });
      await refreshToolsMetaInfo();
      await refreshGitPullStatus({ force: true });
    } catch (e) {
      showError("git_log", e);
    }
  });

  bindOnce("btnGitResetRepo", async () => {
    const title = getUIText("git_reset_repo_title", "Reset Repository");
    const msg = getUIText(
      "git_reset_repo_confirm",
      "Warning: This will remove origin and re-add 'ajouatom/openpilot'.\nAll local changes will be lost. Proceed?"
    );

    try {
      const preview = await runTool("git_reset_repo_preview");
      const branches = preview.branches || [];
      if (!branches.length) {
        toolsLogNotice(getUIText("git_reset_repo_no_branches", "No branches found"), { label: "git_reset_repo" });
        return;
      }

      const selected = await openAppDialog({
        mode: "choice",
        title: getUIText("branch_select", "Select Branch"),
        message: getUIText("git_reset_repo_branch_message", "Select branch to reset to"),
        cancelLabel: UI_STRINGS[LANG].cancel || "Cancel",
        choices: branches.map(b => ({ label: b, value: b })),
      });
      if (!selected) return;

      if (!await appConfirm(msg + "\n\n" + selected, { title, danger: true })) return;
      const fetched = await runTool("git_reset_repo_fetch");
      if (!fetched.branches?.includes(selected)) {
        throw new Error(getUIText("git_reset_repo_missing", "Selected branch no longer available. Refresh the list."));
      }
      await runTool("git_reset_repo_checkout", { branch: selected });
      toolsLogNotice(getUIText("git_reset_repo_done", "Reset to '{branch}' complete", { branch: selected }), { label: "git_reset_repo" });
      await refreshToolsMetaInfo();
      await refreshGitPullStatus({ force: true });

      if (await appConfirm(UI_STRINGS[LANG].confirm_reboot || "Reboot now?", {
        title: UI_STRINGS[LANG].reboot || "Reboot",
      })) {
        await runTool("reboot");
      }
    } catch (e) {
      showError("git_reset_repo", e);
    }
  });

  bindOnce("btnResetCalib", async () => {
    const title = getUIText("reset_calib_title", "ReCalibration");
    const msg = getUIText("reset_calib_confirm", "Are you sure you want to reset calibration?\nDevice will reboot automatically.");
    if (!await appConfirm(msg, { title })) return;
    try {
      await runTool("reset_calib");
    } catch (e) {
      showError("reset_calib", e);
    }
  });

  bindOnce("btnDeviceLang", async () => {
    const choices = (window.CarrotDeviceLanguageOptions || [])
      .map((lang) => ({ label: lang.name, value: lang.code }));
    const val = await openAppDialog({
      mode: "choice",
      title: getUIText("device_lang", "Device Language"),
      message: getUIText("device_lang_select_prompt", "Select language for the device UI"),
      cancelLabel: UI_STRINGS[LANG]?.cancel || "Cancel",
      choices
    });
    if (!val) return;
    try {
      await setParam("LanguageSetting", val);
      if (typeof setWebLanguage === "function") {
        setWebLanguage(val, { persist: true });
      }
      const rebootMsg = getUIText("setting_changed_reboot", "Setting changed. Reboot now?");
      if (await appConfirm(rebootMsg, { title: getUIText("reboot", "Reboot") })) {
        await runTool("reboot");
      }
    } catch (e) {
      showError("shell_cmd", e);
    }
  });


  bindOnce("btnSendTmuxLog", async () => {
    try {
      const j = await runTool("send_tmux_log");
      if (j.file) {
        window.location.href = j.file;
      }
    } catch (e) {
      showError("send_tmux_log", e);
    }
  });

  bindOnce("btnSendTmuxServerLog", async () => {
    try {
      const j = await runTool("server_tmux_log");
      if (j.file) {
        window.location.href = j.file;
      }
    } catch (e) {
      showError("server_tmux_log", e);
    }
  });

  bindOnce("btnDeleteVideos", async () => {
    if (!await appConfirm(UI_STRINGS[LANG].delete_videos_confirm || "Delete ALL videos?", { title: "delete videos" })) return;
    try {
      await runTool("delete_all_videos");
    } catch (e) {
      showError("delete_all_videos", e);
    }
  });

  bindOnce("btnDeleteLogs", async () => {
    if (!await appConfirm(UI_STRINGS[LANG].delete_logs_confirm || "Delete ALL logs?", { title: "delete logs" })) return;
    try {
      await runTool("delete_all_logs");
    } catch (e) {
      showError("delete_all_logs", e);
    }
  });

  bindOnce("btnRebuildAll", async () => {
    if (!await appConfirm(UI_STRINGS[LANG].rebuild_confirm || "Rebuild all?", { title: "Rebuild All" })) return;
    try {
      await runTool("rebuild_all");
    } catch (e) {
      showError("rebuild_all", e);
    }
  });

  bindOnce("btnSteeringSummary", async () => {
    const title = getUIText("steering_summary", "Steering summary");
    if (!await appConfirm(getUIText("steering_save", "Save counts and error totals to this browser? No upload."), { title })) return;
    try {
      const response = await fetch("/api/steering_summary", {
        method: "POST", mode: "same-origin", cache: "no-store", redirect: "error",
        headers: { "X-Carrot-Study": "download" },
      });
      if (!response.ok) {
        const key = { 403: "steering_permission", 404: "steering_empty", 409: "steering_offroad" }[response.status];
        return appAlert(getUIText(key || "steering_failed", "Summary unavailable"), { title });
      }
      const data = await response.json();
      const file = new Blob([JSON.stringify(data, null, 2)], { type: "application/json" });
      const link = document.createElement("a");
      link.href = URL.createObjectURL(file);
      link.download = "carrot-steering.json";
      document.body.appendChild(link);
      link.click();
      link.remove();
      setTimeout(() => URL.revokeObjectURL(link.href), 30000);
    } catch {
      appAlert(getUIText("steering_failed", "Summary unavailable"), { title });
    }
  });

  bindOnce("btnBackupSettings", async () => {
    try {
      const j = await runTool("backup_settings");
      if (j.file) window.location.href = j.file;
    } catch (e) {
      showError("backup_settings", e);
    }
  });

  bindOnce("btnRestoreSettings", async () => {
    const inp = document.createElement("input");
    inp.type = "file";
    inp.accept = "application/json,text/plain,*/*";
    inp.style.display = "none";

    inp.onchange = async () => {
      if (!inp.files || !inp.files[0]) return;

      if (!await appConfirm(UI_STRINGS[LANG].restore_confirm || "Restore settings from file?", {
        title: UI_STRINGS[LANG].restore || "Restore",
      })) {
        return;
      }

      let activityId = null;
      try {
        const labels = getActionLabel("backup_settings");
        activityId = typeof beginAppActivity === "function"
          ? beginAppActivity("tools", labels.running || "restore settings")
          : null;
        toolsMetaSet(labels.running);
        toolsLogNotice(labels.running || "Restore settings", { label: "restore settings", clearProgress: false });
        toolsProgressSet(null, { active: true, indeterminate: true });

        const fd = new FormData();
        fd.append("file", inp.files[0]);

        const j = await requestJson("/api/params_restore", { method: "POST", body: fd });

        toolsMetaSet(labels.done);
        toolsProgressSet(100, { active: true, indeterminate: false });
        toolsLogNotice(JSON.stringify(j.result, null, 2), { label: "restore settings", meta: false, clearProgress: false });
        if (activityId && typeof endAppActivity === "function") {
          endAppActivity(activityId);
          activityId = null;
        }

        if (await appConfirm(UI_STRINGS[LANG].restore_done_reboot || "Restore done.\nReboot now?", {
          title: UI_STRINGS[LANG].reboot || "Reboot",
        })) {
          await runTool("reboot");
        }
      } catch (e) {
        showError("backup_settings", e);
      } finally {
        if (activityId && typeof endAppActivity === "function") endAppActivity(activityId);
        window.setTimeout(() => toolsProgressSet(null, { active: false }), 900);
        inp.remove();
      }
    };

    document.body.appendChild(inp);
    inp.click();
  });

  function getAllSettingNames(settingsObj) {
    if (!settingsObj || !settingsObj.items_by_group) return [];
    const names = [];
    Object.values(settingsObj.items_by_group).forEach(list => {
      list.forEach(item => names.push(item.name));
    });
    return names;
  }

  async function buildSettingsJsonText() {
    if (!SETTINGS || !SETTINGS.items_by_group) {
      const j = await getJson("/api/settings");
      if (j.ok) SETTINGS = j;
    }
    if (!SETTINGS || !SETTINGS.items_by_group) {
      return { text: "", count: 0 };
    }
    const allNames = getAllSettingNames(SETTINGS).filter((name) => name !== "CarrotResearchMode");
    const values = await bulkGet(allNames);
    const orderedValues = {};
    allNames.forEach((name) => {
      orderedValues[name] = values[name] ?? "";
    });
    return {
      text: JSON.stringify(orderedValues, null, 2),
      count: allNames.length,
    };
  }

  bindOnce("btnCopySettings", async () => {
    try {
      const { text, count } = await buildSettingsJsonText();
      if (!text) {
        toolsLogNotice(getUIText("settings_not_loaded", "Settings not loaded"), { label: "copy settings" });
        return;
      }
      copyToClipboard(text);
      toolsLogNotice(getUIText("copy_settings_done", "{count} params copied", { count }), { label: "copy settings" });
    } catch (e) {
      showError("copy settings", e);
    }
  });

  bindOnce("btnViewSettings", async () => {
    try {
      const { text, count } = await buildSettingsJsonText();
      if (!text) {
        toolsLogNotice(getUIText("settings_not_loaded", "Settings not loaded"), { label: "view settings" });
        return;
      }
      appAlert(text, {
        title: getUIText("settings_title", "Settings ({count} params)", { count }),
        copyText: text,
      });
    } catch (e) {
      showError("view settings", e);
    }
  });

  bindOnce("btnReboot", async () => {
    if (!await appConfirm(UI_STRINGS[LANG].confirm_reboot || "Reboot now?", {
      title: UI_STRINGS[LANG].reboot || "Reboot",
    })) return;
    try {
      await runTool("reboot");
    } catch (e) {
      showError("reboot", e);
    }
  });

  const sysCmdForm = document.getElementById("sysCmdForm");
  const sysCmdInput = document.getElementById("sysCmdInput");
  bindNodeOnce(sysCmdForm, "submitBound", (ev) => {
    ev.preventDefault();
    runSystemCommand();
  }, "submit");

  const btnSysCmdInfo = document.getElementById("btnSysCmdInfo");
  const sysCmdHelpPanel = document.getElementById("sysCmdHelpPanel");
  const maybeShowSysCmdHint = () => {
    if (!sysCmdInput || !sysCmdHelpPanel || !sysCmdHelpPanel.hidden) return;
    const now = Date.now();
    const cooldownUntil = Number(sysCmdInput.dataset.hintCooldownUntil || "0");
    if (now < cooldownUntil) return;
    sysCmdInput.dataset.hintCooldownUntil = String(now + 3200);
    showAppToast(getUIText("sys_cmd_help", "Allowed: pull, status, branch, log, git ..., df, free, uptime"), {
      tone: "hint",
      duration: 1700,
    });
  };

  bindNodeOnce(sysCmdInput, "hintFocusBound", () => {
    if (!sysCmdInput.value.trim()) maybeShowSysCmdHint();
  }, "focus");

  bindNodeOnce(sysCmdInput, "hintInputBound", () => {
    if (sysCmdInput.value.trim().length === 1) maybeShowSysCmdHint();
  }, "input");

  bindNodeOnce(btnSysCmdInfo, "toggleBound", () => {
    if (!sysCmdHelpPanel) return;
    const nextOpen = sysCmdHelpPanel.hidden;
    sysCmdHelpPanel.hidden = !nextOpen;
    btnSysCmdInfo.setAttribute("aria-expanded", nextOpen ? "true" : "false");
  });
}

const CarrotToolsRuntime = Object.freeze({
  init: initToolsPage,
  refreshGitPullStatus,
  renderLanguage: rerenderPageLangUi,
  run: runTool,
  scheduleWarmup: scheduleUiWarmup,
  showError,
  logNotice: toolsLogNotice,
  getCommandPreview: getToolCommandPreview,
  renderMeta: renderToolsMeta,
});

Object.assign(globalThis, {
  CarrotLocalVoice: localVoice,
  CarrotToolsRuntime,
  initToolsPage,
  refreshGitPullStatus,
  rerenderPageLangUi,
  runTool,
  scheduleUiWarmup,
  showError,
  toolsLogNotice,
  getToolCommandPreview,
  renderToolsMeta,
});

export {
  CarrotToolsRuntime,
  initToolsPage,
  refreshGitPullStatus,
  rerenderPageLangUi,
  runTool,
  scheduleUiWarmup,
  showError,
  toolsLogNotice,
  getToolCommandPreview,
  renderToolsMeta,
};
