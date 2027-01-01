const DOWNLOAD_KINDS = [
  ["road", "dashcam_download_road", "Front video (fcamera)"],
  ["wide", "dashcam_download_wide", "Wide video (ecamera)"],
  ["rlog", "dashcam_download_rlog", "Full log (rlog)"],
];

const pad = (value) => String(value).padStart(2, "0");

// Times are entered and shown in this browser's time zone. Each boundary is
// sent with its own UTC offset, so the device's time zone does not matter.
export function dashcamDownloadFields(epochSeconds) {
  const local = new Date(epochSeconds * 1000);
  return {
    date: `${local.getFullYear()}-${pad(local.getMonth() + 1)}-${pad(local.getDate())}`,
    time: `${pad(local.getHours())}:${pad(local.getMinutes())}:${pad(local.getSeconds())}`,
  };
}

export function dashcamUtcOffset(date) {
  const minutes = -date.getTimezoneOffset();
  const sign = minutes < 0 ? "-" : "+";
  return `${sign}${pad(Math.floor(Math.abs(minutes) / 60))}:${pad(Math.abs(minutes) % 60)}`;
}

/** `YYYY-MM-DDTHH:MM[:SS]` in this browser's zone -> the same text with its offset, or null. */
export function dashcamDownloadBoundary(localText) {
  const date = new Date(localText);
  return Number.isNaN(date.getTime()) ? null : { text: `${localText}${dashcamUtcOffset(date)}`, epoch: date.getTime() };
}

export function dashcamDownloadBounds(ranges) {
  let startEpoch = Infinity;
  let endEpoch = 0;
  for (const range of ranges) {
    if (!(range?.startEpoch > 0 && range.endEpoch > range.startEpoch)) continue;
    startEpoch = Math.min(startEpoch, range.startEpoch);
    endEpoch = Math.max(endEpoch, range.endEpoch);
  }
  return endEpoch ? { startEpoch, endEpoch } : null;
}

function dateTimeLabel(epochSeconds) {
  const { date, time } = dashcamDownloadFields(epochSeconds);
  return `${date} ${time}`;
}

function rangeLabels(ranges) {
  return ranges.map(({ startEpoch, endEpoch }) => `${dateTimeLabel(startEpoch)} – ${dateTimeLabel(endEpoch)}`).join("\n");
}

export function dashcamDownloadLabel() {
  return getUIText("dashcam_download_range", "Download dashcam range");
}

export function openDashcamDownload({ bounds, source, selectedCount = 0 } = {}) {
  const t = (key, fallback, vars) => getUIText(key, fallback, vars);
  const label = (key, fallback) => escapeHtml(t(key, fallback));
  const kindLabels = Object.fromEntries(DOWNLOAD_KINDS.map(([kind, key, fallback]) => [kind, t(key, fallback)]));
  const today = new Date();
  today.setHours(0, 0, 0, 0);
  const midnight = today.getTime() / 1000;
  const start = dashcamDownloadFields(bounds?.startEpoch ?? midnight);
  const end = dashcamDownloadFields(bounds?.endEpoch ?? midnight + 24 * 60 * 60);
  const dialog = document.createElement("dialog");
  dialog.className = "dashcam-download-dialog";
  dialog.setAttribute("aria-labelledby", "dashcamDownloadTitle");
  dialog.innerHTML = `
    <form class="dashcam-download-form">
      <h2 id="dashcamDownloadTitle" tabindex="-1" autofocus>${escapeHtml(dashcamDownloadLabel())}</h2>
      ${source ? `<p class="dashcam-download-source">${escapeHtml(source)}</p>` : ""}
      ${bounds && selectedCount > 1 ? `<p>${label("dashcam_download_between_selected", "The suggested time range also includes any recordings between the selected segments.")}</p>` : ""}
      <p>${escapeHtml(t("dashcam_download_timezone", "Times are in this browser's time zone (UTC{offset})", { offset: dashcamUtcOffset(new Date()) }))}</p>
      <p>${label("dashcam_download_whole", "Includes whole original segments and may include additional footage and location data.")}</p>
      <fieldset>
        <legend>${label("dashcam_download_start", "Start")}</legend>
        <div class="dashcam-download-fields">
          <input class="input-text" name="startDate" type="date" aria-label="${label("dashcam_download_start_date", "Start date")}" value="${start.date}" required>
          <input class="input-text" name="startTime" type="time" step="1" aria-label="${label("dashcam_download_start_time", "Start time")}" value="${start.time}" required>
        </div>
      </fieldset>
      <fieldset>
        <legend>${label("dashcam_download_end", "End")}</legend>
        <div class="dashcam-download-fields">
          <input class="input-text" name="endDate" type="date" aria-label="${label("dashcam_download_end_date", "End date")}" value="${end.date}" required>
          <input class="input-text" name="endTime" type="time" step="1" aria-label="${label("dashcam_download_end_time", "End time")}" value="${end.time}" required>
        </div>
      </fieldset>
      <fieldset class="dashcam-download-kinds">
        <legend>${label("dashcam_download_files", "Original files")}</legend>
        ${DOWNLOAD_KINDS.map(([kind]) => `<label><input type="checkbox" name="kind" value="${kind}" checked> ${escapeHtml(kindLabels[kind])}</label>`).join("")}
      </fieldset>
      <div class="dashcam-download-result" aria-live="polite">
        <p data-download-status></p>
        <p data-download-included hidden></p>
        <p data-download-gaps hidden></p>
        <p data-download-missing hidden></p>
        <p data-download-untimed hidden></p>
      </div>
      <div class="dashcam-download-actions">
        <button type="button" class="smallBtn" data-download-close>${label("dashcam_download_close", "Close")}</button>
        <button type="submit" class="smallBtn">${label("dashcam_download_preview", "Check files")}</button>
        <a class="smallBtn btn--filled" data-download-link download hidden>${label("dashcam_download_tar", "Download TAR")}</a>
      </div>
    </form>`;

  const form = dialog.querySelector("form");
  const link = dialog.querySelector("[data-download-link]");
  let previewRequest;

  const show = (part, value = "") => {
    const element = dialog.querySelector(`[data-download-${part}]`);
    element.textContent = value;
    element.hidden = !value;
  };
  const invalidate = () => {
    previewRequest?.abort();
    link.hidden = true;
    link.removeAttribute("href");
    for (const part of ["status", "included", "gaps", "missing", "untimed"]) show(part);
  };
  const checkFiles = async () => {
    invalidate();
    const fields = new FormData(form);
    const from = dashcamDownloadBoundary(`${fields.get("startDate")}T${fields.get("startTime")}`);
    const until = dashcamDownloadBoundary(`${fields.get("endDate")}T${fields.get("endTime")}`);
    if (!(from && until && from.epoch < until.epoch)) {
      show("status", t("dashcam_download_invalid_time", "The end must be after the start."));
      return;
    }
    const kinds = fields.getAll("kind");
    if (!kinds.length) {
      show("status", t("dashcam_download_pick_file", "Select at least one file type."));
      return;
    }
    const query = new URLSearchParams({ start: from.text, end: until.text });
    for (const kind of kinds) query.append("kind", kind);
    const controller = new AbortController();
    previewRequest = controller;
    show("status", t("dashcam_download_checking", "Checking recordings…"));
    try {
      const response = await fetch(`/api/dashcam/download-preview?${query}`, { signal: controller.signal });
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      const plan = await response.json();
      if (controller.signal.aborted) return;
      const size = plan.bytes >= 1024 ** 3
        ? `${(plan.bytes / 1024 ** 3).toFixed(1)} GB`
        : `${(plan.bytes / 1024 ** 2).toFixed(1)} MB`;
      const segments = plan.segments.filter((segment) => Object.keys(segment.files).length).length;
      show("status", plan.fileCount
        ? t("dashcam_download_count", "{segments} segments · {files} files · {size}", { segments, files: plan.fileCount, size })
        : t("dashcam_download_empty", "No selected files are available in this range."));
      if (plan.included.length) {
        show("included", `${t("dashcam_download_included", "Included recording ranges")}\n${rangeLabels(plan.included)}`);
      }
      if (plan.gaps.length) {
        show("gaps", `${t("dashcam_download_gaps", "Uncovered requested times")}\n${rangeLabels(plan.gaps)}`);
      }
      const missing = kinds.filter((kind) => plan.missing[kind]).map((kind) => t(
        "dashcam_download_missing_kind", "{kind} ({count} segments)", { kind: kindLabels[kind], count: plan.missing[kind] },
      ));
      if (missing.length) {
        show("missing", `${t("dashcam_download_missing", "Unavailable files")}\n${missing.join("\n")}`);
      }
      if (plan.untimedCount) show("untimed", t(
        "dashcam_download_untimed", "{count} stored segments have no usable timestamp.", { count: plan.untimedCount },
      ));
      if (plan.fileCount) {
        link.href = `/api/dashcam/download-range?${query}`;
        link.hidden = false;
      }
    } catch {
      if (!controller.signal.aborted) show("status", t("dashcam_download_failed", "Could not check recordings. Try again."));
    }
  };
  form.addEventListener("input", invalidate);
  form.addEventListener("submit", (event) => {
    event.preventDefault();
    void checkFiles();
  });
  dialog.querySelector("[data-download-close]").addEventListener("click", () => dialog.close());
  const completion = new Promise((resolve) => {
    dialog.addEventListener("close", () => {
      previewRequest?.abort();
      dialog.remove();
      resolve();
    }, { once: true });
  });
  document.body.append(dialog);
  dialog.showModal();
  if (bounds) void checkFiles();
  return completion;
}
