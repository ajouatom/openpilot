import { getOrCreateTeslaWorldViewRuntime } from "./runtime.js";

export const TESLA_WORLDVIEW_CONTENT_ID = "tesla_worldview";
export const TESLA_WORLDVIEW_SUPPORTED_SLOTS = Object.freeze(["primary", "secondary"]);
export const TESLA_WORLDVIEW_SUPPORTED_SOURCES = Object.freeze(["live", "replay"]);

const contentSingletons = new WeakMap();

function resolveTarget(options) {
  return options.target || globalThis;
}

export function createTeslaWorldViewContent(options = {}) {
  const target = resolveTarget(options);
  const driveContentApi = options.driveContentApi || target.DriveContent;
  const runtime = options.runtime || getOrCreateTeslaWorldViewRuntime({ ...options, target });
  if (typeof driveContentApi?.create !== "function" || !runtime?.root) return null;

  let mountedHost = null;
  let source = String(options.context?.source || options.source || "live");
  const content = driveContentApi.create(TESLA_WORLDVIEW_CONTENT_ID, {
    mount(host) {
      if (!host || typeof host.appendChild !== "function") {
        throw new TypeError("Tesla WorldView content requires a slot host");
      }
      if (runtime.root.parentNode !== host) host.appendChild(runtime.root);
      mountedHost = host;
    },
    activate(context = {}) {
      source = String(context.source || source || "live");
      return runtime.activate({ ...context, source });
    },
    deactivate(context = {}) {
      return runtime.deactivate(context);
    },
    resize(rect) {
      return runtime.resize(rect);
    },
    status() {
      return {
        source,
        mountedHostId: String(mountedHost?.id || ""),
        runtime: runtime.status(),
      };
    },
    destroy() {
      runtime.destroy();
      mountedHost = null;
      if (contentSingletons.get(target) === content) contentSingletons.delete(target);
    },
  });
  return content;
}

export function getOrCreateTeslaWorldViewContent(options = {}) {
  const target = resolveTarget(options);
  const existing = contentSingletons.get(target);
  if (existing) return existing;
  const content = createTeslaWorldViewContent({ ...options, target });
  if (content) contentSingletons.set(target, content);
  return content;
}

export function createTeslaWorldViewContentFactory(defaultOptions = {}) {
  return function teslaWorldViewContentFactory(context = {}) {
    const target = defaultOptions.target || globalThis;
    return getOrCreateTeslaWorldViewContent({
      ...defaultOptions,
      target,
      context,
      source: context.source,
    });
  };
}

export function createTeslaWorldViewContentDescriptor(options = {}) {
  return Object.freeze({
    id: TESLA_WORLDVIEW_CONTENT_ID,
    labelKey: "web_drive_layout_content_tesla_worldview",
    factory: createTeslaWorldViewContentFactory(options),
    supportedSlots: TESLA_WORLDVIEW_SUPPORTED_SLOTS,
    supportedSources: TESLA_WORLDVIEW_SUPPORTED_SOURCES,
    singleton: true,
  });
}

export function installTeslaWorldViewContentGlobal(target = globalThis, content = null) {
  target.DriveContentTeslaWorldView = content;
  return content;
}
