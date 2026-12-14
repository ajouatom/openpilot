"use strict";

/* 기기 화면(C3·C4)의 NOO 배지와 같은 상태를 서버에서 받아온다.
 * 판정 규칙은 rust/crates/mapsd/src/noo.rs 한 곳에만 있다. 이 모듈은 HUD가 보이는
 * 동안만 1초마다 묻고, 리플레이 중에는 묻지 않는다(지금 기기의 상태이지 녹화 당시의
 * 상태가 아니다). 주소가 없는 서버나 끊긴 연결에서는 배지를 숨긴다. */
const PERIOD_MS = 1000;
// Wi-Fi가 한두 번 놓친 응답으로 배지가 깜박이지 않게 한다.
const STALE_MS = 3500;

export const NOO_STATES = Object.freeze(["active", "waiting", "no_map"]);

export function createNooStatus(target, { guided = () => false, onChange = () => {} } = {}) {
  let running = false;
  let timer = 0;
  let generation = 0;
  let current = null;
  let receivedAt = 0;

  function publish(next) {
    const state = NOO_STATES.includes(next) ? next : null;
    if (state === current) return;
    current = state;
    onChange(state);
  }

  async function poll(id) {
    if (target.CarrotVisionReplay?.isActive?.()) {
      publish(null);
    } else if (!target.document?.hidden) {
      try {
        const response = await target.fetch(`/api/navigation/noo?guided=${guided() ? 1 : 0}`, {
          cache: "no-store",
          signal: target.AbortSignal?.timeout?.(STALE_MS),
        });
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        const payload = await response.json();
        // 묻는 사이 HUD가 숨었거나 리플레이가 시작됐으면 버린다.
        if (id !== generation) return;
        receivedAt = Date.now();
        publish(target.CarrotVisionReplay?.isActive?.() ? null : payload?.state);
      } catch {
        if (id !== generation) return;
        if (Date.now() - receivedAt > STALE_MS) publish(null);
      }
    }
    if (id === generation) timer = target.setTimeout(() => poll(id), PERIOD_MS);
  }

  function start() {
    if (running || typeof target.fetch !== "function") return;
    running = true;
    generation += 1;
    void poll(generation);
  }

  function stop() {
    if (!running) return;
    running = false;
    generation += 1;
    target.clearTimeout(timer);
    publish(null);
  }

  return Object.freeze({ start, stop, state: () => current });
}
