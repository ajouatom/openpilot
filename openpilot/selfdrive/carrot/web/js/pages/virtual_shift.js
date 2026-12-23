// Tools > 가상 변속 모드(시험중). Talks only to /api/virtual-shift (carrot-server bluetooth_http/virtual_shift.rs): soundd
// plays the comma speaker, car_audio the car, js/realtime/engine_sound.js this phone. The car itself is picked on the
// Bluetooth page, opened in its car mode.
(() => {
  const WORDS = {
    ko: {
      title: "가상 변속 모드(시험중)", close: "닫기", enable: "켜기",
      how: "양쪽 패들을 0.5초 누르면 켜지고, 다시 0.5초 누르면 꺼짐. 켜지면 D(자동)로 시작. 양쪽을 짧게 누르면 자동과 수동이 바뀜. P·N단에서는 페달로 공회전 RPM이 오름.",
      caution: "시험 기능. 변속할 때 차가 순간 덜컥하고, 켜진 동안 패들로 회생제동을 조절할 수 없음.",
      sound: "엔진 소리", tone: { pops: "팝콘", low: "저음", rough: "거친 소리" }, toneHow: "50이 기본. 팝콘은 세게 밟다 발을 뗄 때만 나고, 에코에서는 안 남.", none: "소리 없음", listen: "▶ 듣기", stop: "■ 멈춤", parked: "듣기는 정차·크루즈 해제 상태에서만 됩니다.",
      output: "소리 나올 곳", comma: "콤마 스피커", carSpeaker: "차 스피커", pickFirst: "먼저 차를 연결하세요.",
      phone: "휴대폰 (당근웹)", phoneHere: "여기서 듣기", phoneOther: "이 휴대폰에서는 나지 않음.", phoneTouch: "화면을 한 번 누르면 소리가 남.", phoneDelay: (ms) => `지금 지연 약 ${ms} ms(휴대폰 계산).`,
      phoneHow: "이 휴대폰에서 남. 차와 블루투스로 이어져 있으면 차에서 들림. 당근웹을 열어 두어야 하고, 크기는 주행 화면 「소리」의 웹 볼륨을 따름.",
      feel: "변속 모드", feelHow: "달리는 중에도 바로 바뀜. 1과 2는 크루즈가 켜져 있을 때만 느껴짐. 3은 레드라인에서도 떨림.", feels: ["변속 모드 1 · 짧게 끊기", "변속 모드 2 · 밀어 주기", "변속 모드 3 · 핸들 진동"],
      range: "RPM 영역", rangeHow: "D가 쓰는 회전수. 페달을 깊게 밟을수록 높은 회전수까지 씀. 가상 변속 중 차간 버튼을 길게 눌러도 바뀜.", ranges: ["에코 1,050~4,500", "일반 1,200~6,000", "스포츠 1,800~6,600"],
      gears: "기어비", gear: (n) => `${n}단`, finals: ["종감속 1·2·5·6단", "종감속 3·4·7·8단"], gearsHow: "없는 단은 0. 종감속이 하나인 차는 두 칸에 같은 값.", save: "저장", standard: "아반떼 N 값으로",
      gearsBad: "저장 안 됨. 위 단으로 갈수록 기어비×종감속이 작아져야 하고, 2단 이상이어야 합니다.",
      car: "차 블루투스", carNone: "연결할 차를 고르지 않음", connected: "연결됨", connecting: "연결 중", offline: "연결 안 됨",
      errors: { radio: "블루투스를 켜지 못함", unpaired: "페어링이 지워짐. 다시 연결하세요", silent: "차가 응답하지 않음", refused: "차가 연결을 거절함", format: "차가 받는 소리 형식이 없음", lost: "차가 연결을 끊음", paused: "차가 소리를 멈춤. 차 오디오를 블루투스로 바꾸세요", off: "블루투스가 꺼져 있음", gone: "블루투스가 다시 시작됨" },
      connect: "차 블루투스 연결", unuse: "사용 안 함", refused: "정차하고 크루즈를 해제한 뒤 다시 누르세요.",
    },
    en: {
      title: "Virtual gear shift (testing)", close: "Close", enable: "On",
      how: "Hold both paddles for 0.5 s to start, and again to end. It starts in D (automatic). Tap both to change between automatic and manual. In P and N the pedal revs the engine.",
      caution: "Test feature. The car jolts for a moment on a shift, and while the mode is on the paddles cannot set the regen level.",
      sound: "Engine sound", tone: { pops: "Exhaust pops", low: "Bass", rough: "Roughness" }, toneHow: "50 is standard. It pops only when you lift off after a hard pull, and never in Eco.", none: "No sound", listen: "▶ Listen", stop: "■ Stop", parked: "Listening works only while stationary with cruise off.",
      output: "Play through", comma: "comma speaker", carSpeaker: "Car speaker", pickFirst: "Connect the car first.",
      phone: "Phone (Carrot Web)", phoneHere: "Listen here", phoneOther: "Not playing on this phone.", phoneTouch: "Touch the screen once to start the sound.", phoneDelay: (ms) => `Delay now about ${ms} ms (as the phone reckons).`,
      phoneHow: "Plays on this phone, and in the car when the phone is on the car's Bluetooth. Keep Carrot Web open. Its volume is the Web volume under Sound on the driving screen.",
      feel: "Shift mode", feelHow: "Changes at once, also while driving. 1 and 2 are felt only with cruise on. 3 vibrates at the redline too.", feels: ["Shift mode 1 · short cut", "Shift mode 2 · push", "Shift mode 3 · wheel vibration"],
      range: "Rev range", rangeHow: "The revs that D uses: the deeper the pedal, the higher. Holding the gap button in the mode changes it too.", ranges: ["Eco 1,050-4,500", "Normal 1,200-6,000", "Sport 1,800-6,600"],
      gears: "Gear ratios", gear: (n) => `Gear ${n}`, finals: ["Final drive 1·2·5·6", "Final drive 3·4·7·8"], gearsHow: "0 for gears the car does not have. With one final drive, enter it twice.", save: "Save", standard: "Back to Avante N",
      gearsBad: "Not saved. Ratio times final drive must get smaller with every gear, and there must be at least 2 gears.",
      car: "Car Bluetooth", carNone: "No car selected", connected: "Connected", connecting: "Connecting", offline: "Not connected",
      errors: { radio: "Bluetooth did not start", unpaired: "Not paired any more. Connect the car again", silent: "The car does not answer", refused: "The car refused the connection", format: "The car takes none of the sound formats", lost: "The car ended the connection", paused: "The car stopped the sound. Switch the car audio to Bluetooth", off: "Bluetooth is off", gone: "Bluetooth was restarted" },
      connect: "Connect the car", unuse: "Not used", refused: "Stop, switch cruise off and press again.",
    },
    zh: {
      title: "虚拟换挡模式(测试中)", close: "关闭", enable: "开启",
      how: "同时按住左右拨片 0.5 秒开启，再按住 0.5 秒关闭。开启后为 D(自动)。短按左右拨片可切换自动与手动。在 P、N 挡踩踏板可提高怠速转速。",
      caution: "测试功能。换挡时车辆会瞬间顿挫，模式开启期间无法用拨片调节动能回收。",
      sound: "发动机声音", tone: { pops: "回火声", low: "低音", rough: "粗犷感" }, toneHow: "50 为默认。仅在大力加速后松开踏板时出现回火声，经济模式下没有。", none: "无声音", listen: "▶ 试听", stop: "■ 停止", parked: "仅可在停车且退出巡航时试听。",
      output: "播放位置", comma: "comma 扬声器", carSpeaker: "车载扬声器", pickFirst: "请先连接车辆。",
      phone: "手机 (Carrot Web)", phoneHere: "在此播放", phoneOther: "不在此手机播放。", phoneTouch: "点一下屏幕即可开始播放。", phoneDelay: (ms) => `当前延迟约 ${ms} 毫秒（手机估算）。`,
      phoneHow: "在此手机播放；手机已连接车载蓝牙时从车内发声。请保持 Carrot Web 打开，音量由行驶画面「声音」中的网页音量决定。",
      feel: "换挡模式", feelHow: "行驶中也立即生效。1 和 2 仅在巡航开启时有感。3 在红线转速时也会振动。", feels: ["换挡模式 1 · 短暂中断", "换挡模式 2 · 推动", "换挡模式 3 · 方向盘振动"],
      range: "转速范围", rangeHow: "D 使用的转速。踏板越深，转速越高。模式中长按车距按钮也可切换。", ranges: ["经济 1,050~4,500", "普通 1,200~6,000", "运动 1,800~6,600"],
      gears: "齿比", gear: (n) => `${n} 挡`, finals: ["主减速比 1·2·5·6 挡", "主减速比 3·4·7·8 挡"], gearsHow: "没有的挡位填 0。只有一个主减速比时两格填相同数值。", save: "保存", standard: "恢复 Avante N",
      gearsBad: "未保存。齿比×主减速比必须逐挡减小，且至少有 2 个挡位。",
      car: "车载蓝牙", carNone: "未选择车辆", connected: "已连接", connecting: "连接中", offline: "未连接",
      errors: { radio: "蓝牙未能启动", unpaired: "配对已失效，请重新连接车辆", silent: "车辆没有响应", refused: "车辆拒绝了连接", format: "车辆不支持可用的音频格式", lost: "车辆断开了连接", paused: "车辆停止了播放，请将车内音频切换为蓝牙", off: "蓝牙已关闭", gone: "蓝牙已重新启动" },
      connect: "连接车载蓝牙", unuse: "不使用", refused: "请停车并退出巡航后重试。",
    },
  };
  const lang = () => (typeof LANG !== "undefined" && WORDS[LANG] ? LANG : "en");
  const t = (key) => WORDS[lang()][key];
  const el = (tag, text, cls) => { const e = document.createElement(tag); if (text != null) e.textContent = text; if (cls) e.className = cls; return e; };
  const part = (id) => dialog.querySelector(`[data-shift="${id}"]`);
  const region = (id, tag, cls) => { const e = el(tag, null, cls); e.dataset.shift = id; return e; };
  const btn = (label, onclick) => { const b = el("button", label, "btn"); b.type = "button"; b.onclick = onclick; return b; };
  let dialog, timer, state = null, busy = false, edited = false;

  async function api(path, payload) {
    const response = await fetch(path, payload ? {
      method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(payload),
    } : { cache: "no-store" });
    if (response.status === 409) throw new Error(t("refused"));
    if (!response.ok) throw new Error(await response.text());
    return response.json();
  }
  const change = (operation, payload = {}) => run(() => api(`/api/virtual-shift/${operation}`, payload));

  // The page shows what is stored: a refused change jumps back with the refresh.
  async function run(action) {
    if (busy) return;
    busy = true; part("error").textContent = "";
    try { await action(); } catch (error) { part("error").textContent = error.message; }
    try { await refresh(); } catch (error) { part("error").textContent = error.message; }
    busy = false;
  }

  function choice(group, value, label, onpick) {
    const line = el("div", null, "shift-line"), name = el("label"), input = el("input");
    input.type = "radio"; input.name = `shift-${group}`; input.value = String(value); input.onchange = onpick;
    name.append(input, el("span", label)); line.append(name);
    return line;
  }

  function fillSounds() {  // once: a later refresh only moves the marks
    const list = part("sounds");
    for (const sound of state.sounds) {
      const line = choice("sound", sound.id, sound[lang()], () => change("sound", { sound: sound.id }));
      const listen = btn("", () => {
        if (state.preview === sound.id) { change("stop"); return; }
        if (state.output === 2) CarrotEngineSound.play(true);  // heard where it is pressed
        change("preview", { sound: sound.id });
      });
      listen.dataset.listen = String(sound.id); listen.dataset.name = sound[lang()];
      line.append(listen); list.append(line);
    }
    list.append(choice("sound", 0, t("none"), () => change("sound", { sound: 0 })));
  }

  function pickOutput(output) {
    if (output === 1 && !state.car.address) {  // nothing to play through yet: show where the car is connected
      render();
      part("error").textContent = t("pickFirst");
      part("connect").scrollIntoView({ block: "center" }); part("connect").focus();
      return;
    }
    CarrotEngineSound.play(output === 2);  // within the touch: a browser starts no sound later
    change("output", { output });
  }

  const gearFields = () => Array.from({ length: 10 }, (_, index) => part(`gear${index}`));
  // What is typed stays until it is saved or taken back.
  function saveGears(text) {
    run(async () => {
      try { await api("/api/virtual-shift/gears", { gears: text }); }
      catch (error) { throw error.message.includes("invalid gears") ? new Error(t("gearsBad")) : error; }
      edited = false;
    });
  }

  function gearTable() {
    const table = el("div", null, "shift-gears");
    for (let index = 0; index < 10; index += 1) {
      const cell = el("label", null, index < 8 ? "" : "shift-final"), field = region(`gear${index}`, "input");
      Object.assign(field, { type: "number", min: "0", step: "0.001", inputMode: "decimal", oninput: () => { edited = true; } });
      cell.append(el("span", index < 8 ? t("gear")(index + 1) : t("finals")[index - 8]), field); table.append(cell);
    }
    return table;
  }

  function toneSliders() {
    const box = el("div", null, "shift-tone");
    for (const key of ["pops", "low", "rough"]) {
      const line = el("label"), slide = region(`tone-${key}`, "input"), shown = region(`tone-${key}-value`, "output");
      Object.assign(slide, { type: "range", min: "0", max: "100", step: "5" });
      slide.oninput = () => { shown.textContent = slide.value; };
      slide.onchange = () => change("tone", { ...state.tone, [key]: Number(slide.value) });
      line.append(el("span", t("tone")[key]), slide, shown); box.append(line);
    }
    return box;
  }

  function carLine({ address, name, state: link, error }) {
    if (!address) return t("carNone");
    const words = { connected: "connected", playing: "connected", connecting: "connecting" };
    const [code, ...detail] = error.split(" "), why = t("errors")[code];  // car_audio: a code, then BlueZ's own word
    return [name || address, t(words[link] || "offline"), why && detail.length ? `${why} (${detail.join(" ")})` : why || error].filter(Boolean).join(" · ");
  }

  function render() {
    if (!part("sounds").childElementCount) fillSounds();
    part("enable").checked = state.enabled;
    for (const input of dialog.querySelectorAll('input[name="shift-sound"]')) input.checked = Number(input.value) === state.sound;
    for (const input of dialog.querySelectorAll('input[name="shift-output"]')) input.checked = Number(input.value) === state.output;
    for (const input of dialog.querySelectorAll('input[name="shift-range"]')) input.checked = Number(input.value) === state.range;
    for (const input of dialog.querySelectorAll('input[name="shift-feel"]')) input.checked = Number(input.value) === state.feel;
    for (const [key, value] of Object.entries(state.tone)) {
      if (document.activeElement === part(`tone-${key}`) && busy === false) continue;  // under the finger
      part(`tone-${key}`).value = part(`tone-${key}-value`).textContent = String(value);
    }
    if (!edited) [...state.gears.ratios, ...state.gears.finals].forEach((value, index) => { gearFields()[index].value = String(value); });
    for (const listen of dialog.querySelectorAll("[data-listen]")) {
      const playing = Number(listen.dataset.listen) === state.preview;
      listen.textContent = t(playing ? "stop" : "listen");
      listen.disabled = !playing && !state.stationary;
      listen.setAttribute("aria-label", `${listen.textContent.slice(2)}: ${listen.dataset.name}`);
    }
    const phone = CarrotEngineSound.status();
    part("phone").hidden = state.output !== 2;
    part("here").hidden = state.output !== 2 || phone.on;
    part("phone").textContent = !phone.on ? t("phoneOther") : !phone.running ? t("phoneTouch")
      : [phone.delay && t("phoneDelay")(phone.delay), t("phoneHow")].filter(Boolean).join(" ");
    part("parked").hidden = state.stationary;
    part("car").textContent = carLine(state.car);
    part("unuse").hidden = !state.car.address;
  }

  async function refresh() {
    const next = await api("/api/virtual-shift");
    if (!dialog?.open) return;
    state = next; render();
  }

  function open() {
    if (dialog?.open) return;
    dialog?.remove(); state = null; busy = edited = false;
    dialog = el("dialog", null, "carrot-shift-dialog");
    dialog.setAttribute("aria-label", t("title"));
    const head = el("div", null, "shift-row");
    head.append(el("h2", t("title")), btn(t("close"), () => dialog.close()));
    const error = region("error", "p", "shift-error"); error.setAttribute("role", "alert");
    const enable = region("enable", "input"); enable.type = "checkbox"; enable.setAttribute("role", "switch");
    enable.onchange = () => change("enable", { enabled: enable.checked });
    const toggle = el("label", null, "shift-line shift-switch"); toggle.append(el("strong", t("enable")), enable);
    const parked = region("parked", "p", "shift-note"); parked.textContent = t("parked"); parked.hidden = true;
    const sounds = region("sounds", "div"), outputs = el("div"), carRow = el("div", null, "shift-row");
    sounds.setAttribute("role", "radiogroup"); sounds.setAttribute("aria-label", t("sound"));
    outputs.setAttribute("role", "radiogroup"); outputs.setAttribute("aria-label", t("output"));
    outputs.append(...["comma", "carSpeaker", "phone"].map((key, output) => choice("output", output, t(key), () => pickOutput(output))));
    const phone = region("phone", "p", "shift-note"); phone.setAttribute("role", "status");
    const here = btn(t("phoneHere"), () => { CarrotEngineSound.play(true); render(); }); here.dataset.shift = "here";
    const feels = el("div"); feels.setAttribute("role", "radiogroup"); feels.setAttribute("aria-label", t("feel"));
    feels.append(...t("feels").map((label, index) => choice("feel", index + 1, label, () => change("feel", { feel: index + 1 }))));
    const ranges = el("div"); ranges.setAttribute("role", "radiogroup"); ranges.setAttribute("aria-label", t("range"));
    ranges.append(...t("ranges").map((label, range) => choice("range", range, label, () => change("range", { range }))));
    const gearRow = el("div", null, "shift-row"), save = btn(t("save"), () => saveGears(gearFields().map((field) => field.value || "0").join(",")));
    const standard = btn(t("standard"), () => saveGears("")); save.dataset.shift = "save"; standard.dataset.shift = "standard";
    gearRow.append(save, standard);
    const car = region("car", "p"); car.setAttribute("role", "status");
    const connect = btn(t("connect"), () => CarrotBluetooth.openCar()); connect.dataset.shift = "connect";
    const unuse = btn(t("unuse"), () => run(() => api("/api/bluetooth/car-forget", {}))); unuse.dataset.shift = "unuse"; unuse.hidden = true;
    carRow.append(connect, unuse);
    dialog.append(head, error, toggle, el("p", t("how"), "shift-note"), el("p", t("caution"), "shift-note shift-caution"),
      el("h3", t("feel")), feels, el("p", t("feelHow"), "shift-note"),
      el("h3", t("range")), ranges, el("p", t("rangeHow"), "shift-note"), el("h3", t("gears")), gearTable(), el("p", t("gearsHow"), "shift-note"), gearRow,
      el("h3", t("sound")), sounds, toneSliders(), el("p", t("toneHow"), "shift-note"), parked, el("h3", t("output")), outputs, phone, here, el("h3", t("car")), car, carRow);
    dialog.addEventListener("close", () => clearTimeout(timer));
    document.body.append(dialog); dialog.showModal();
    let failed = false;
    const poll = async () => {
      try { if (!busy) await refresh(); if (failed) part("error").textContent = ""; failed = false; }
      catch (problem) { failed = true; part("error").textContent = problem.message; }
      finally { if (dialog.open) timer = setTimeout(poll, 1000); }
    };
    poll();
  }

  function bind() {
    const button = document.getElementById("btnToolsVirtualShift");
    if (button) { button.textContent = t("title"); button.onclick = open; }
  }
  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", bind); else bind();
  window.addEventListener("carrot:languagechange", bind);
})();
