"use strict";

import { el, setHidden } from "../dom.js";

/* NOO 배지 — 기기 화면과 같은 색.
 * active=초록 바탕(경로를 받아 주행) / waiting=흰 글자(목적지 없음) /
 * no_map=주황 글자(안내 중인데 경로 지도가 모델에 안 들어감). null이면 숨긴다. */
const LABELS = Object.freeze({
  active: "NOO 작동 중",
  waiting: "NOO 대기, 경로 없음",
  no_map: "NOO 경로 지도 없음",
});

export function createNooBadge(doc) {
  const root = el(doc, "div", { class: "chud-noo", text: "NOO", attrs: { role: "status" } });

  function set(state) {
    const label = LABELS[state];
    root.dataset.state = label ? state : "";
    root.setAttribute("aria-label", label || "");
    setHidden(root, !label);
  }

  set(null);
  return { el: root, set };
}
