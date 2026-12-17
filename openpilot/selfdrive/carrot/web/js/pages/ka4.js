"use strict";

// KA4 is a display and settings shortcut. Never write driving parameters here.
(() => {
  const el = id => document.getElementById(id);
  const panel = el("ka4Panel");
  const panes = Array.from(panel.querySelectorAll("[data-ka4-pane]"));
  const text = (id, value) => { el(id).textContent = value; };
  const key = "ka4.jetson.origin";
  let pending, timer;
  function address(raw) {
    try {
      const url = new URL(raw);
      if (url.protocol === "https:" && !url.username && !url.password &&
          !url.search && !url.hash && url.pathname === "/" &&
          !/^(192\.168\.60|172\.29\.77)\./.test(url.hostname)) return url.origin + "/";
    } catch {}
    return "";
  }
  function dashboard(url) {
    el("ka4Origin").value = url;
    const visit = el("ka4Visit");
    if (url) visit.href = url;
    else visit.removeAttribute("href");
    visit.hidden = !url;
  }
  function restore() {
    let stored;
    try { stored = localStorage.getItem(key); } catch {}
    dashboard(address(stored) || address(el("jetson-diagnostics-nav")?.getAttribute("href")));
  }
  el("ka4Origin").oninput = () => { el("ka4Visit").hidden = true; };
  el("ka4Save").onclick = () => {
    const raw = el("ka4Origin").value.trim();
    const url = address(raw);
    if (raw && !url) {
      text("ka4Note", "인증 정보나 경로가 없는 HTTPS 주소를 입력하세요. Jetson 전용 IP는 사용할 수 없습니다.");
      return;
    }
    try {
      if (url) localStorage.setItem(key, url);
      else localStorage.removeItem(key);
      restore();
      text("ka4Note", url ? "이 브라우저에 저장했습니다." : "한방팩 기본 링크로 복원했습니다.");
    } catch {
      dashboard(url);
      text("ka4Note", "브라우저가 저장을 차단했습니다. 이번에만 사용합니다.");
    }
  };
  function renderCar(car) {
    text("ka4Scc", car ? (car.scc ? "작동 중" : "대기") : "신호 대기");
    text("ka4Gap", [1, 2, 3, 4].includes(car?.gap) ? car.gap + "단계" : "–");
    const active = car?.available && car.active;
    text("ka4Signal", active ? "안내 수신" : car?.available ? "안내 대기" : "신호 대기");
    text("ka4Speed", active && car.speed > 0 && car.speed <= 160 ? Math.round(car.speed) + " km/h" : "–");
    const turn = ["", "분기", "합류"][car?.junction];
    const side = ["", "왼쪽 ", "오른쪽 "][car?.side] || "";
    const valid = car?.available && turn && Number.isFinite(car.distance) && car.distance >= 0 && car.distance <= 600;
    text("ka4Junction", valid ? side + turn + " · " + Math.round(car.distance) + " m" : "–");
  }
  function renderDevice(data) {
    for (const id of ["ka4Ip", "ka4DeviceIp"]) text(id, data?.address || "확인 대기");
    text("ka4Pack", typeof data?.onepack === "boolean" ? (data.onepack ? "설치 파일 있음" : "미확인") : "–");
    text("ka4Link", data?.link || "최근 정보 없음");
    text("ka4Model", data?.active ? (data.model || "활성") : "활성 정보 없음");
  }
  async function read(path, signal) {
    const res = await fetch(path, {signal, cache: "no-store"});
    if (!res.ok) throw Error(String(res.status));
    const json = await res.json();
    if (!json.ok) throw Error("unavailable");
    return json;
  }
  function stop() {
    clearTimeout(timer);
    pending?.abort();
    pending = null;
    renderCar(null);
    renderDevice(null);
  }
  async function refresh() {
    if (!panel.open || document.hidden) return;
    const job = pending = new AbortController();
    const started = performance.now();
    const timeout = setTimeout(() => job.abort(), 1600);
    const [live, device] = await Promise.allSettled([
      read("/api/live_runtime?force=1", job.signal),
      read("/api/ka4_status", job.signal),
    ]);
    clearTimeout(timeout);
    if (pending !== job || !panel.open || document.hidden) return;
    const msg = live.value;
    const fresh = performance.now() - started < 1500 && msg?.runtime?.serviceAlive?.carState === true &&
      Number.isFinite(msg.snapshotAgeMs) && msg.snapshotAgeMs < 1500;
    renderCar(fresh ? msg.services?.carState : null);
    renderDevice(device.value?.ka4);
    timer = setTimeout(refresh, 1600);
  }
  for (const button of panes) button.onclick = () => {
    for (const tab of panes) {
      const selected = tab === button;
      tab.setAttribute("aria-pressed", String(selected));
      el(tab.dataset.ka4Pane).hidden = !selected;
    }
    text("ka4Note", "주차 중에 설정을 변경하세요.");
  };
  for (const button of panel.querySelectorAll("[data-ka4-setting]")) button.onclick = async () => {
    panel.close();
    try {
      if (await openAssistantSetting(button.dataset.ka4Setting) === "opened") return;
    } catch {}
    if (!panel.open) panel.showModal();
    text("ka4Note", "이 버전에서 해당 설정을 열 수 없습니다.");
    stop();
    refresh();
  };
  el("btnKa4").onclick = () => {
    if (panel.open) return;
    stop();
    restore();
    panes[0].click();
    panel.showModal();
    refresh();
  };
  el("ka4Close").onclick = () => panel.close();
  panel.addEventListener("close", () => { if (!panel.open) stop(); });
  document.addEventListener("visibilitychange", () => {
    if (!panel.open) return;
    stop();
    if (!document.hidden) refresh();
  });
})();
