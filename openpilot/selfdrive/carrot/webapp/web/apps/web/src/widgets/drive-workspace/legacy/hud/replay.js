"use strict";

import { el } from "./dom.js";
import { applyHudDegradation, createHudLayoutObserver } from "./layout.js";
import { injectStyle } from "./style.js";
import { createClock } from "./widgets/clock.js";
import { createSpeedLimitSign } from "./widgets/speed_limit_sign.js";
import { createSpeedPanel } from "./widgets/speed_panel.js";

// Build only the recorded widgets. No live bridge, global overlay, or wall timer.
export function createReplayOverlay(host, fontUrl) {
  const doc = host.ownerDocument;
  injectStyle(doc, fontUrl);
  const clock = createClock(doc);
  const limit = createSpeedLimitSign(doc);
  const speed = createSpeedPanel(doc);
  const row = el(doc, "div", { class: "chud-row" }, [clock.el]);
  const topLeft = el(doc, "div", { class: "chud-zone chud-zone--tl" }, [row, limit.el]);
  const bottomLeft = el(doc, "div", { class: "chud-zone chud-zone--bl" }, [speed.el]);
  const root = el(doc, "div", {
    class: "chud", attrs: { "data-carrot-hud": "overlay", "aria-hidden": "true" },
  }, [topLeft, bottomLeft]);
  root.style.setProperty("--chud-devtemp-height", "0px");
  host.appendChild(root);
  const layout = createHudLayoutObserver(root, () => {
    applyHudDegradation(root, { topLeft, bottomLeft });
  }, doc.defaultView);
  let visibility;

  function update(data) {
    row.hidden = !data.clock;
    if (data.clock) clock.update(data);
    limit.update(data);
    speed.update(data);
    // Recheck collision priorities only when a widget appears or disappears.
    const next = Number(row.hidden) + 2 * Number(limit.el.hasAttribute("hidden"));
    if (visibility !== next) {
      visibility = next;
      layout.schedule();
    }
  }

  function destroy() {
    layout.destroy();
    root.remove();
  }
  return { root, update, destroy };
}
