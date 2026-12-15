export const MAPBOX_CONTENT_ID = "mapbox";

const REFRESH_MS = 500;
const REQUEST_TIMEOUT_MS = 5000;
const STATUS_KEYS = Object.freeze({
  offroad: "drive_mapbox_offroad",
  route: "drive_mapbox_route",
  position: "drive_mapbox_position",
  tiles: "drive_mapbox_tiles",
  instruction: "drive_mapbox_instruction",
  route_position: "drive_mapbox_route_position",
  route_match: "drive_mapbox_route_match",
  route_recalculating: "drive_mapbox_route_recalculating",
  slow: "drive_mapbox_slow",
  unavailable: "drive_mapbox_unavailable",
});

export function createMapboxContent({ target = globalThis, document = target.document } = {}) {
  if (!target.DriveContent?.create || !document) return null;

  const text = (key) => target.getUIText?.(key) || key;
  const panel = document.createElement("section");
  panel.className = "drive-mapbox";

  const viewport = document.createElement("div");
  viewport.className = "drive-mapbox__viewport";
  const image = document.createElement("img");
  image.hidden = true;
  const status = document.createElement("p");
  status.setAttribute("role", "status");
  viewport.append(image, status);

  const footer = document.createElement("footer");
  const search = document.createElement("a");
  search.href = "/navigation";
  search.target = "_blank";
  search.rel = "noopener";
  const attribution = document.createElement("span");
  for (const [title, href] of [
    ["© Mapbox", "https://www.mapbox.com/about/maps/"],
    ["© OpenStreetMap", "https://www.openstreetmap.org/copyright"],
    ["Protomaps", "https://protomaps.com/"],
    ["Improve this map", "https://apps.mapbox.com/feedback/"],
  ]) {
    const link = document.createElement("a");
    link.href = href;
    link.target = "_blank";
    link.rel = "noopener noreferrer";
    link.textContent = title;
    attribution.append(link);
  }
  const billing = document.createElement("a");
  billing.href = "/navigation#billingTitle";
  billing.target = "_blank";
  billing.rel = "noopener";
  attribution.append(billing);
  footer.append(search, attribution);
  panel.append(viewport, footer);

  let active = false;
  let request;
  let refreshTimer;
  let imageUrl;
  let state = "waiting";
  const follow = target.CarrotMapFollow?.create(image, () => wait("position"));

  function setImage(url) {
    follow?.clear();
    if (imageUrl) target.URL.revokeObjectURL(imageUrl);
    imageUrl = url;
    if (url) image.src = url;
    else image.removeAttribute("src");
    image.hidden = !url;
    status.hidden = Boolean(url);
  }

  function wait(reason) {
    state = reason;
    const message = text(Object.hasOwn(STATUS_KEYS, reason) ? STATUS_KEYS[reason] : "drive_mapbox_waiting");
    if (status.textContent !== message) status.textContent = message;
    setImage(null);
  }

  function stop() {
    target.clearTimeout(refreshTimer);
    request?.abort();
    request = undefined;
    wait("waiting");
  }

  async function refresh() {
    const controller = new target.AbortController();
    request = controller;
    const deadline = target.setTimeout(() => controller.abort(), REQUEST_TIMEOUT_MS);
    try {
      const started = follow ? target.performance.now() : 0;
      const response = await target.fetch(follow?.url() || "/api/navigation/map.png", {
        cache: "no-store",
        signal: controller.signal,
      });
      const reason = response.headers.get("X-Nav-Map-Status");
      if (response.status === 200 && reason === "ready") {
        if (follow && response.headers.get("Content-Type")?.includes("application/json")) {
          if (await follow.show(await response.json(), started,
              () => request === controller && !controller.signal.aborted && active)) {
            image.hidden = status.hidden = true;
            if (imageUrl) target.URL.revokeObjectURL(imageUrl);
            imageUrl = undefined;
            state = "ready";
          }
          return;
        }
        const blob = await response.blob();
        if (request !== controller || controller.signal.aborted) return;
        state = "ready";
        setImage(target.URL.createObjectURL(blob));
      } else if (request === controller) {
        if (response.ok && reason === "route_match" && follow?.roadsOnly()) {
          state = reason;
          return;
        }
        wait(response.ok ? reason : "unavailable");
      }
    } catch (_) {
      if (request === controller) wait("unavailable");
    } finally {
      target.clearTimeout(deadline);
      if (request === controller) {
        request = undefined;
        if (active && !document.hidden) {
          refreshTimer = target.setTimeout(refresh, follow?.active() ? 160 : REFRESH_MS);
        }
      }
    }
  }

  function visibilityChanged() {
    stop();
    if (active && !document.hidden) void refresh();
  }

  return target.DriveContent.create(MAPBOX_CONTENT_ID, {
    mount(host) { host.append(panel); },
    activate() {
      if (active) return;
      active = true;
      image.alt = text("drive_mapbox_title");
      panel.setAttribute("aria-label", image.alt);
      search.textContent = text("drive_mapbox_search");
      billing.textContent = text("drive_mapbox_billing");
      document.addEventListener("visibilitychange", visibilityChanged);
      visibilityChanged();
    },
    deactivate() {
      active = false;
      document.removeEventListener("visibilitychange", visibilityChanged);
      stop();
    },
    status() { return { mapStatus: state }; },
    destroy() { panel.remove(); },
  });
}
