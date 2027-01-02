// The driving view has two looks: the camera's picture (Carrot Vision) and this one, the road drawn in 3D. Which of them is shown in Vision's place is kept in this
// browser only; the camera is what it begins with. This file is part of the always loaded drive bundle: three.js and the rest come when the view is first shown.
import { wordsOf } from "./words.js";

const DRIVE_3D_CONTENT_ID = "drive_3d";
const VISION_CONTENT_ID = "vision", KEY = "carrot_drive_view", BUNDLE_ID = "drive.3d.runtime";

function wants3d(target = globalThis) {
  try { return target.localStorage?.getItem(KEY) === "3d"; } catch { return false; }
}
/** The layout with this view where Vision is, if this browser wants it. */
export function withDriveView(layout, target = globalThis) {
  if (!layout || !wants3d(target)) return layout;
  const look = (id) => (id === VISION_CONTENT_ID ? DRIVE_3D_CONTENT_ID : id);
  return Object.freeze({ ...layout, area1Content: look(layout.area1Content), area2Content: look(layout.area2Content) });
}
function choose(target, on) {
  try { if (on) target.localStorage.setItem(KEY, "3d"); else target.localStorage.removeItem(KEY); } catch { /* not kept then */ }
  target.DriveWorkspaceRuntime?.sync?.();
}
export function installDriveViewButton(target = globalThis) {
  target.document?.getElementById("btnDrive3d")?.addEventListener("click", () => choose(target, true));
}

let loading = null;
function load(target) {
  if (target.CarrotDrive3d) return Promise.resolve(target.CarrotDrive3d);
  loading ||= new Promise((resolve, reject) => {
    const script = target.document.createElement("script");
    script.src = target.CarrotAssetUrl.resolve(BUNDLE_ID);
    script.onload = () => resolve(target.CarrotDrive3d);
    script.onerror = () => { script.remove(); loading = null; reject(new Error("the 3D view did not load")); };
    target.document.head.append(script);
  });
  return loading;
}

export const drive3dDescriptor = (target = globalThis) => Object.freeze({
  id: DRIVE_3D_CONTENT_ID, labelKey: "drive_3d_title", supportedSlots: ["primary", "secondary"], supportedSources: ["live"], singleton: true,
  factory: () => createDrive3dContent(target),
});
export function createDrive3dContent(target = globalThis) {
  const { document, DriveContent } = target;
  if (!DriveContent?.create || !document) return null;
  const root = document.createElement("section"), note = document.createElement("p"), controls = document.createElement("div"), back = document.createElement("button"), say = wordsOf(target);
  root.className = "drive-3d"; note.className = "drive-3d__note"; note.setAttribute("role", "status"); controls.className = "carrot-stage__controls"; controls.setAttribute("role", "group");
  back.type = "button"; back.className = "carrot-stage__controlBtn"; back.addEventListener("click", () => choose(target, false));
  controls.append(back); root.append(note, controls);
  let view = null, active = false, turn = 0;

  async function open() {
    const mine = ++turn;
    const failed = (error) => {
      target.console?.warn?.("[3d view]", error);
      if (mine === turn) { view = null; note.textContent = say("failed"); }
    };
    note.textContent = say("connecting");
    try {
      const { createView } = await load(target);
      if (mine !== turn || !active) return;
      view = createView({ root, controls, failed, target });
      note.textContent = ""; root.append(controls);
    } catch (error) { failed(error); }
  }
  return DriveContent.create(DRIVE_3D_CONTENT_ID, {
    mount(host) { host.append(root); },
    activate() {
      if (active) return false;
      active = true;
      root.setAttribute("aria-label", target.getUIText?.("drive_3d_title") || "3D"); back.textContent = target.getUIText?.("drive_3d_camera") || "Camera";
      void open();
      return true;
    },
    deactivate() {
      active = false; turn++;
      view?.destroy(); view = null;
      return true;
    },
    resize() { view?.resize(); return Boolean(view); },
    status: () => view?.status() || {},
    destroy() { root.remove(); },
  });
}
