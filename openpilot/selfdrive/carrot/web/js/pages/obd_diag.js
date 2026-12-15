// Tools > OBD 진단기(시험중). Talks only to /api/obd/* (server/features/obd_diag.py); obdd owns the BLE dongle.
// shortcut: plain script outside web/src (no esbuild run here: node_modules absent, phone hotspot); move into
// src/features/tools when the bundle is next rebuilt.
(() => {
  const t = (key, ko) => (typeof getUIText === "function" ? getUIText(`obd_${key}`, ko) : ko);
  const TABS = [["live", "실시간"], ["cells", "셀"], ["ecu", "ECU 데이터"], ["obd", "OBD 표준"], ["dtc", "고장코드"], ["info", "모듈 정보"], ["link", "연결"]];
  const LIVE = [
    ["socBms", "SOC (BMS)", "%", 1], ["socDisplay", "SOC (표시)", "%", 1], ["soh", "SOH", "%", 1],
    ["packVoltage", "팩 전압", "V", 1], ["packCurrent", "팩 전류", "A", 1], ["packPower", "팩 출력", "kW", 2],
    ["availChargePower", "충전 가능 출력", "kW", 2], ["availDischargePower", "방전 가능 출력", "kW", 2],
    ["requestedChargeCurrent", "요청 충전 전류", "A", 1], ["remainingEnergy", "잔여 에너지", "kWh", 2],
    ["battTempMax", "배터리 최고 온도", "°C", 0], ["battTempMin", "배터리 최저 온도", "°C", 0], ["battHeaterTemp", "배터리 히터", "°C", 0],
    ["cellVoltageMax", "셀 최고", "V", 2, "cellVoltageMaxNo"], ["cellVoltageMin", "셀 최저", "V", 2, "cellVoltageMinNo"],
    ["cumEnergyCharged", "누적 충전", "kWh", 1], ["cumEnergyDischarged", "누적 방전", "kWh", 1],
    ["cumChargeAh", "누적 충전", "Ah", 1], ["cumDischargeAh", "누적 방전", "Ah", 1], ["operatingHours", "운행 시간", "h", 1],
    ["isolationKohm", "절연 저항", "kΩ", 0], ["auxBatteryVoltage", "보조 배터리", "V", 1],
    ["motorRpmFront", "모터 회전수 (앞)", "rpm", 0], ["motorRpmRear", "모터 회전수 (뒤)", "rpm", 0], ["motorTorque", "모터 토크", "N·m", 1],
    ["dcLinkVoltage", "DC 링크 전압", "V", 1], ["inverterCapVoltage", "인버터 캡 전압", "V", 0], ["mcuTemp", "MCU 온도", "°C", 1],
    ["indoorTemp", "실내 온도", "°C", 1], ["outdoorTemp", "외기 온도", "°C", 1],
  ];
  // Non-EV Hyundai/Kia (obdd profile "ice"): SAE J1979 Mode 01 from the engine ECU 7E0, plus FATC temps.
  const LIVE_ICE = [
    ["engineRpm", "엔진 회전수", "rpm", 0], ["engineLoad", "엔진 부하", "%", 1], ["coolantTemp", "냉각수 온도", "°C", 0],
    ["intakeAirTemp", "흡기 온도", "°C", 0], ["fuelLevel", "연료 잔량", "%", 1], ["controlModuleVoltage", "제어 모듈 전압", "V", 2],
    ["ambientAirTemp", "외기 온도 (엔진)", "°C", 0], ["indoorTemp", "실내 온도", "°C", 1], ["outdoorTemp", "외기 온도", "°C", 1],
  ];
  const ENGINE_ECU = "7E0";
  const WHEELS = ["FL", "FR", "RL", "RR"];
  const MODULES = 32, PER_MODULE = 6;  // E-GMP 192S = 32 modules x 6 cells (owner's project); 220135/36 give one % per module
  const fin = (x) => typeof x === "number" && Number.isFinite(x);
  const detClass = (x) => (x <= 97.5 ? "obd-det-bad" : x < 99.5 ? "obd-det-mid" : "obd-det-ok");  // owner's dashboard thresholds
  let dialog, timer, tab = "live", ecuSel = "7E4", data = null, busy = false, cancel = false, infoFull = false;
  const prevHex = new Map();
  const results = { obd: [], dtc: {}, info: {} };

  const el = (tag, text, cls) => { const e = document.createElement(tag); if (text != null) e.textContent = text; if (cls) e.className = cls; return e; };
  const num = (v, d) => (typeof v === "number" && Number.isFinite(v) ? v.toFixed(d) : "-");
  const body = () => dialog.querySelector("[data-obd=body]");
  const setError = (msg) => { dialog.querySelector("[data-obd=error]").textContent = msg || ""; };
  const btn = (label, onclick, cls = "btn") => { const b = el("button", label, cls); b.type = "button"; b.onclick = onclick; return b; };

  async function post(path, payload) {
    const r = await fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(payload) });
    if (!r.ok) throw new Error(await r.text());
    return r.json();
  }

  function table(rows) {
    const tb = el("table", null, "obd-table");
    for (const cells of rows) {
      const tr = el("tr");
      cells.forEach((c) => { const td = el("td"); if (c instanceof Node) td.append(c); else td.textContent = c ?? "-"; tr.append(td); });
      tb.append(tr);
    }
    return tb;
  }

  function decodedText(d) {
    if (d == null) return "";
    if (typeof d !== "object") return String(d);
    if ("value" in d) return `${d.name ?? ""} ${d.value}${d.unit ? ` ${d.unit}` : ""}`.trim();
    return Object.entries(d).map(([k, v]) => `${k}=${Array.isArray(v) ? `[${v.map((x) => (Array.isArray(x) ? x.join("/") : x)).join(", ")}]` : v}`).join("  ");
  }

  function hexDiff(key, hx) {
    // bytes that differ from the previous value of this DID stay highlighted until the next change
    let seen = prevHex.get(key);
    if (!seen) prevHex.set(key, seen = { hx, old: null });
    else if (seen.hx !== hx) Object.assign(seen, { old: seen.hx, hx });
    const span = el("span", null, "obd-hex");
    for (let i = 0; i < hx.length; i += 2) {
      const b = el("span", hx.slice(i, i + 2) + " ");
      if (seen.old && seen.old.slice(i, i + 2) !== hx.slice(i, i + 2)) b.className = "obd-changed";
      span.append(b);
    }
    return span;
  }

  function renderLive(live) {
    const rows = (live.profile === "ice" ? LIVE_ICE : LIVE).map(([k, label, unit, d, noKey]) => [t(k, label), `${num(live[k], d)} ${unit}${noKey && live[noKey] ? ` (#${live[noKey]})` : ""}`]);
    (live.tires || []).forEach((tire, i) => rows.push([`${t("tire", "타이어")} ${WHEELS[i]}`, `${num(tire[0], 1)} psi · ${num(tire[1], 0)} °C`]));
    body().replaceChildren(table(rows));
  }

  function renderCells(live) {
    const all = live.cellVoltages || [], det = live.moduleDeterioration || [], temps = live.moduleTemps || [];
    const v = all.filter(fin);
    const out = [];
    const avg = v.length ? v.reduce((a, b) => a + b, 0) / v.length : NaN;
    if (v.length) {
      const max = Math.max(...v), min = Math.min(...v);
      out.push(el("p", `${t("cellSummary", "셀")} ${v.length}${t("count", "개")} · 평균 ${avg.toFixed(3)} V · 최고 ${max.toFixed(2)} · 최저 ${min.toFixed(2)} · 편차 ${((max - min) * 1000).toFixed(0)} mV`));
    }
    if (fin(live.deteriorationMin)) {
      const at = (n) => (n ? ` (셀 #${n} · M${String(Math.ceil(n / PER_MODULE)).padStart(2, "0")})` : "");
      out.push(el("p", `${t("detSummary", "열화도")} 최저 ${live.deteriorationMin.toFixed(1)} %${at(live.deteriorationMinCellNo)} · 최고 ${num(live.deteriorationMax, 1)} %${at(live.deteriorationMaxCellNo)} · SOH ${num(live.soh, 1)} %`));
    }
    if (det.some(fin)) {  // same tile look as the 192-cell grid (owner 12-08): one tile per module, % with color
      const grid = el("div", null, "obd-cells obd-det-grid");
      det.slice(0, MODULES).forEach((x, m) => {
        const c = el("div", null, fin(x) ? detClass(x) : "");
        c.append(el("small", `M${String(m + 1).padStart(2, "0")}`), el("b", fin(x) ? x.toFixed(1) : "-"));
        c.title = `M${String(m + 1).padStart(2, "0")} · 셀 #${m * PER_MODULE + 1}~${(m + 1) * PER_MODULE}`;
        grid.append(c);
      });
      out.push(el("h3", t("detGrid", "열화도 (모듈 32, %)")), grid);
    }
    if (v.length || det.some(fin)) {
      const rows = [[t("module", "모듈"), t("moduleVolts", "셀 V 최저 / 평균 / 최고"), t("moduleTemp", "온도"), t("moduleDet", "열화도")]];
      for (let m = 0; m < MODULES; m++) {
        const c = all.slice(m * PER_MODULE, (m + 1) * PER_MODULE).filter(fin);
        const volts = c.length ? `${Math.min(...c).toFixed(2)} / ${(c.reduce((a, b) => a + b, 0) / c.length).toFixed(3)} / ${Math.max(...c).toFixed(2)}` : "-";
        const s = m >> 1;  // shortcut: 16 sensors B01..B16 assumed to cover 2 modules each (order not verified)
        const d = el("span", fin(det[m]) ? `${det[m].toFixed(1)} %` : "-", fin(det[m]) ? detClass(det[m]) : "");
        rows.push([`M${String(m + 1).padStart(2, "0")}`, volts, fin(temps[s]) ? `B${String(s + 1).padStart(2, "0")} ${temps[s].toFixed(0)} °C` : "-", d]);
      }
      out.push(el("h3", t("modules", "모듈별")), table(rows));
    }
    if (v.length) {
      const grid = el("div", null, "obd-cells");
      all.forEach((x, i) => {
        const c = el("div", fin(x) ? x.toFixed(2) : "-");
        c.title = `#${i + 1} · M${String(Math.floor(i / PER_MODULE) + 1).padStart(2, "0")}`;
        if (fin(x)) {
          const dev = Math.max(-1, Math.min(1, (x - avg) / 0.02));  // ±20 mV full scale
          c.style.background = `hsl(${dev < 0 ? 0 : 210} 70% ${45 - Math.abs(dev) * 20}% / ${0.25 + Math.abs(dev) * 0.75})`;
        }
        grid.append(c);
      });
      out.push(el("h3", t("cells", "셀 192")), grid);
    } else out.push(el("p", live.profile === "ice" ? t("noCellsIce", "전기차가 아니라 셀 데이터가 없습니다 (엔진 값은 실시간 탭)")
      : t("noCells", "셀 전압 대기 중 (60초마다 읽음)")));
    body().replaceChildren(...out);
  }

  function renderEcu() {
    if (!body().querySelector("select")) {  // kept across refreshes so an open dropdown is not closed every second
      const select = el("select");
      for (const e of data.meta.ecus) if (e.dids.length) {
        const o = el("option", `${e.ecu} ${e.name} (${e.dids.length})`); o.value = e.ecu; o.selected = e.ecu === ecuSel; select.append(o);
      }
      select.onchange = () => { ecuSel = select.value; refresh().catch((e) => setError(e.message)); };
      body().replaceChildren(select, el("p", t("ecuNote", "열린 ECU의 DID만 주기마다 2개씩 읽습니다 (동글 ~1.9회/초)."), "obd-note"), el("div"));
    }
    const rows = (data.ecuData || []).map((r) => [r.did, r.hex ? decodedText(r.decoded) || hexDiff(`${ecuSel}:${r.did}`, r.hex) : t("waiting", "대기"), r.age == null ? "" : `${r.age}s`]);
    body().lastChild.replaceChildren(table(rows));
  }

  function renderLink(s) {
    const live = s.live || {};
    body().replaceChildren(table([
      [t("param", "ObdBleDongle"), s.enabled ? "ON" : "OFF"], [t("onroad", "시동"), s.onroad ? "ON" : "OFF"],
      [t("state", "obdd 상태"), live.state || s.message], [t("connected", "연결"), live.connected ? "예" : "아니오"],
      [t("dongle", "동글"), live.dongle || "-"], ["MAC", live.mac || "-"], [t("qps", "조회/초"), live.qps ?? "-"],
      [t("lastError", "마지막 오류"), live.lastError || "-"],
    ]), howTo());
  }

  function howTo() {  // same order as Tools > Bluetooth connections (features/tools/bluetooth.js obdSteps)
    const list = el("ol", null, "obd-note");
    [t("how1", "OBD 포트에 블루투스 ELM327 동글을 꽂고 폰 앱은 끕니다(동글은 한 기기에만 붙습니다)."),
     t("how2", "Joongyu Lab > 기기 > OBD 동글(BLE) 수집·타이어 표시를 켭니다."),
     t("how3", "정차·크루즈 해제 상태에서 도구 > 블루투스 연결 > 장치 검색을 누릅니다."),
     t("how4", "내 동글을 찾아 ‘OBD2 동글로 사용’을 누릅니다. 페어링은 필요 없습니다."),
     t("how5", "1분 안에 화면 오른쪽 검은 칸에 타이어 압력·온도가 나오고, 이 탭의 연결이 ‘예’가 됩니다."),
     t("how6", "동글을 바꿀 때는 블루투스 연결에서 ‘삭제’를 누르고 새로 고릅니다.")].forEach((line) => list.append(el("li", line)));
    const box = el("div");
    box.append(el("p", t("howTitle", "OBD2 동글 연결 순서"), "obd-note"), list);
    return box;
  }

  async function runSeq(steps) {
    if (busy) return;
    busy = true; cancel = false; setError(""); render();
    try { for (const step of steps) { if (cancel || !dialog?.open) break; await step(); render(); } }
    catch (error) { setError(error.message); }
    finally { busy = false; render(); }
  }

  function renderObd() {
    const start = btn(t("readPids", "지원 PID 읽고 값 읽기"), () => {
      results.obd = [];
      const ecu = data.live?.profile === "ice" ? ENGINE_ECU : data.meta.mode01Ecu;
      runSeq([async () => {
        const supported = new Set();
        for (let base = 0; base < 0x100; base += 0x20) {
          const r = await post("/api/obd/request", { ecu, req: `01${base.toString(16).padStart(2, "0").toUpperCase()}` });
          if (!r.ok) { results.obd.push([`01${base.toString(16)}`, r.error, ""]); break; }
          (r.decoded?.supported || []).forEach((p) => supported.add(p));
          if (!supported.has(base + 0x20)) break;
        }
        for (const pid of [...supported].sort((a, b) => a - b)) {
          if (cancel || pid % 0x20 === 0) continue;
          const req = `01${pid.toString(16).padStart(2, "0").toUpperCase()}`;
          const r = await post("/api/obd/request", { ecu, req });
          results.obd.push([req.slice(2), r.ok ? decodedText(r.decoded) || t("noFormula", "(해석표 없음)") : r.error, r.hex || ""]);
          render();
        }
      }]);
    });
    start.disabled = busy;
    const ecuShown = data.live?.profile === "ice" ? ENGINE_ECU : data.meta.mode01Ecu;
    body().replaceChildren(start, el("p", `${t("obdNote", "SAE J1979 Mode 01, 물리 주소")} ${ecuShown}`, "obd-note"), table(results.obd));
  }

  function dtcBlock(e) {
    const r = results.dtc[e.ecu];
    const box = el("div", null, "obd-ecu");
    const head = el("div", null, "obd-row");
    head.append(el("strong", `${e.ecu} ${e.name}`), el("span", e.desc, "obd-note"));
    const read = btn(t("read", "읽기"), () => runSeq([() => readDtc(e)])); read.disabled = busy; head.append(read);
    if (e.clear && r?.dtcs?.length) {
      const c = btn(t("clear", "지우기"), () => clearDtc(e, r.dtcs), "btn obd-danger"); c.disabled = busy; head.append(c);
    }
    box.append(head);
    if (r?.error) box.append(el("div", r.error, "obd-note"));
    else if (r?.dtcs) box.append(r.dtcs.length ? table(r.dtcs.map((d) => [`${d.code}-${d.ftb}`, d.status, d.flags.join(", ")])) : el("div", t("noDtc", "고장코드 없음")));
    if (r?.cleared) box.append(el("div", r.cleared, "obd-note"));
    return box;
  }

  async function readDtc(e) {
    const r = await post("/api/obd/request", { ecu: e.ecu, req: "1902FF" });
    results.dtc[e.ecu] = r.ok ? { dtcs: r.decoded?.dtcs || [] } : { error: r.error };
  }

  async function clearDtc(e, dtcs) {
    if (busy) return;
    if (!confirm(t("clearWarn1", "고장의 원인이 사라지는 게 아닙니다. 기록만 지웁니다.\nP단 정차 상태에서만 됩니다. 계속할까요?"))) return;
    if (!confirm(`${e.ecu} ${e.name} (${e.desc})\n${t("clearWarn2", "아래 고장코드를 지웁니다. 지우기 전에 목록을 기기에 백업합니다.")}\n\n${dtcs.map((d) => `${d.code}-${d.ftb}`).join("\n")}`)) return;
    await runSeq([async () => {
      const r = await post("/api/obd/clear", { ecu: e.ecu });
      results.dtc[e.ecu] = { ...results.dtc[e.ecu], cleared: `${t("response", "응답")}: ${r.response} ${r.raw || ""} · ${t("backup", "백업")}: ${r.backup}` };
    }, () => readDtc(e)]);
  }

  function renderDtc() {
    const all = btn(t("readAll", "전체 ECU 읽기"), () => runSeq(data.meta.ecus.map((e) => () => readDtc(e)))); all.disabled = busy;
    body().replaceChildren(all, el("p", t("dtcNote", "UDS 19 02 FF. 지우기는 P단 정차에서만."), "obd-note"), ...data.meta.ecus.map(dtcBlock));
  }

  function renderInfo() {
    const full = el("input"); full.type = "checkbox"; full.checked = infoFull; full.onchange = () => { infoFull = full.checked; };
    const label = el("label", t("infoFull", " F180~F19E 전체")); label.prepend(full);
    const all = btn(t("readAll", "전체 ECU 읽기"), () => {
      const dids = full.checked ? Object.keys(data.meta.ident) : data.meta.quickIdent;
      runSeq(data.meta.ecus.flatMap((e) => dids.map((did) => async () => {
        const r = await post("/api/obd/request", { ecu: e.ecu, req: `22${did}` });
        if (r.ok) (results.info[e.ecu] ||= {})[data.meta.ident[did]] = r.decoded?.value ?? r.hex;
      })));
    });
    all.disabled = busy;
    const blocks = data.meta.ecus.filter((e) => results.info[e.ecu]).map((e) => {
      const box = el("div", null, "obd-ecu"); box.append(el("strong", `${e.ecu} ${e.name}`), table(Object.entries(results.info[e.ecu]))); return box;
    });
    body().replaceChildren(all, label, ...blocks);
  }

  function render() {
    if (!dialog?.open || !data) return;
    dialog.querySelectorAll("[data-tab]").forEach((b) => b.setAttribute("aria-selected", String(b.dataset.tab === tab)));
    const status = dialog.querySelector("[data-obd=status]");
    status.textContent = data.running ? `${data.live.state || ""}${busy ? ` · ${t("busy", "조회 중…")}` : ""}` : data.message;
    const stop = dialog.querySelector("[data-obd=stop]"); stop.hidden = !busy;
    if (tab === "link") return renderLink(data);
    if (!data.running) return body().replaceChildren(el("p", data.message, "obd-message"));
    ({ live: () => renderLive(data.live), cells: () => renderCells(data.live), ecu: renderEcu, obd: renderObd, dtc: renderDtc, info: renderInfo })[tab]();
  }

  async function refresh() {
    const r = await fetch(`/api/obd/live${tab === "ecu" ? `?watch=${ecuSel}` : ""}`, { cache: "no-store" });
    if (!r.ok) throw new Error(await r.text());
    data = await r.json();
    // action tabs re-render only on their own progress, so a 1 s refresh does not reset a checkbox or scroll
    if (!["obd", "dtc", "info"].includes(tab) || !dialog.querySelector("[data-obd=body]").childElementCount) render();
    else dialog.querySelector("[data-obd=status]").textContent = data.running ? `${data.live.state || ""}${busy ? ` · ${t("busy", "조회 중…")}` : ""}` : data.message;
  }

  function open() {
    if (dialog?.open) return;
    dialog?.remove();
    dialog = el("dialog", null, "carrot-obd-dialog");
    dialog.setAttribute("aria-label", t("title", "OBD 진단기(시험중)"));
    const head = el("div", null, "obd-row");
    const stop = btn(t("stop", "중지"), () => { cancel = true; }); stop.dataset.obd = "stop"; stop.hidden = true;
    head.append(el("h2", t("title", "OBD 진단기(시험중)")), stop, btn(t("close", "닫기"), () => dialog.close()));
    const tabs = el("div", null, "obd-tabs"); tabs.setAttribute("role", "tablist");
    for (const [id, label] of TABS) {
      const b = btn(t(`tab_${id}`, label), () => { tab = id; body().replaceChildren(); render(); refresh().catch((e) => setError(e.message)); }, "btn obd-tab");
      b.dataset.tab = id; b.setAttribute("role", "tab"); tabs.append(b);
    }
    const status = el("p", null, "obd-status"); status.dataset.obd = "status"; status.setAttribute("role", "status");
    const error = el("p", null, "obd-error"); error.dataset.obd = "error"; error.setAttribute("role", "alert");
    const main = el("div"); main.dataset.obd = "body";
    dialog.append(head, tabs, status, error, main);
    dialog.addEventListener("close", () => {
      cancel = true; clearTimeout(timer);
      fetch("/api/obd/live", { cache: "no-store" }).catch(() => {});  // drops the ECU-tab watch right away
    });
    document.body.append(dialog);
    dialog.showModal();
    const poll = async () => {
      try { await refresh(); } catch (e) { setError(e.message); }
      finally { if (dialog.open) timer = setTimeout(poll, 1000); }
    };
    poll();
  }

  function bind() {
    const b = document.getElementById("btnToolsObdDiag");
    if (b) { b.textContent = t("title", "OBD 진단기(시험중)"); b.onclick = open; }
  }
  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", bind); else bind();
  window.addEventListener("carrot:languagechange", bind);
})();
