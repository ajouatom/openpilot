/* Original Tesla FSD-inspired WorldView HUD renderer for Carrot Web.
 * Pure HTML5 2D perspective canvas — deep twilight studio atmosphere,
 * PRND + LIMIT plate, bidirectional EV Power/Regen bar, Tesla-blue Autosteer
 * + MAX capsule, horizontal EV battery icon, unobstructed full-height 3D FSD
 * road with 3D overhead traffic light + cyan-blue FSD trajectory tentacle +
 * lane-change carpet, and a unified dark-glass Tesla Navigation card on right.
 */

const STUDIO_BG = "#090c12";
const WHITE = "#f4f8ff";
const SILVER = "#ccd6e4";
const MUTED = "#8a95a8";
const DIM = "#525c6e";
const TESLA_BLUE = "#388eff";
const TESLA_CYAN = "#60bcff";
const REGEN_GREEN = "#30d676";
const AMBER = "#ffa826";
const CORAL = "#f5443e";
const YELLOW_LINE = "#e8b63a";
const GLASS_BG = "rgba(18, 22, 31, 0.88)";
const GLASS_INNER = "rgba(28, 34, 48, 0.92)";
const GLASS_BORDER = "rgba(64, 78, 102, 0.62)";
const FONT_SANS = '"Pretendard", "Noto Sans KR", -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif';
const FONT_NUM = '"Pretendard", "Inter", "SF Pro Display", -apple-system, system-ui, sans-serif';

const MPS_TO_KPH = 3.6;
const KPH_TO_MPH = 0.621371192237334;
const METERS_TO_FEET = 3.280839895013123;
const METERS_PER_MILE = 1609.344;

function num(value, fallback = null) {
  const n = Number(value);
  return Number.isFinite(n) ? n : fallback;
}

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

function lerp(a, b, t) {
  return a + (b - a) * t;
}

function roundRectPath(ctx, x, y, w, h, r) {
  const rr = Math.max(0, Math.min(r, w * 0.5, h * 0.5));
  ctx.beginPath();
  ctx.moveTo(x + rr, y);
  ctx.arcTo(x + w, y, x + w, y + h, rr);
  ctx.arcTo(x + w, y + h, x, y + h, rr);
  ctx.arcTo(x, y + h, x, y, rr);
  ctx.arcTo(x, y, x + w, y, rr);
  ctx.closePath();
}

export function decodeLaneTurnBits(code) {
  const c = Number(code) || 0;
  switch (c) {
    case 1:
    case 8:
    case 12:
    case 14:
    case 16:
      return { left: true, straight: false, right: false };
    case 2:
    case 0:
      return { left: false, straight: true, right: false };
    case 3:
      return { left: true, straight: true, right: false };
    case 4:
    case 13:
    case 19:
      return { left: false, straight: false, right: true };
    case 5:
      return { left: true, straight: false, right: true };
    case 6:
      return { left: false, straight: true, right: true };
    case 7:
      return { left: true, straight: true, right: true };
    default: {
      const left = (c & 0x01) !== 0;
      const straight = (c & 0x02) !== 0;
      const right = (c & 0x04) !== 0;
      return left || straight || right ? { left, straight, right } : { left: false, straight: true, right: false };
    }
  }
}

function formatDistanceParts(distM, isMetric) {
  const d = Math.max(0, Math.round(Number(distM) || 0));
  if (isMetric) {
    if (d >= 1000) return { num: (d / 1000).toFixed(1), unit: "km" };
    return { num: String(d), unit: "m" };
  }
  const ft = d * METERS_TO_FEET;
  if (ft >= 1000) return { num: (d / METERS_PER_MILE).toFixed(1), unit: "mi" };
  return { num: String(Math.round(ft / 10) * 10), unit: "ft" };
}

function formatClockHM(date) {
  return `${date.getHours()}:${String(date.getMinutes()).padStart(2, "0")}`;
}

function resolveSdiLabel(naviSpeed, carrotMan, lang) {
  const ko = lang === "ko";
  if (naviSpeed?.sectionActive) return ko ? "구간단속" : "SECTION CAM";
  const t = num(naviSpeed?.sdiType, null);
  if (t !== null && naviSpeed?.sdiPresent) {
    if (t === 1) return ko ? "신호과속" : "SIGNAL CAM";
    if (t === 2 || t === 3) return ko ? "구간단속" : "SECTION CAM";
    if (t === 4) return ko ? "이동식 단속" : "MOBILE CAM";
    if (t === 7 || t === 8 || t === 22) return ko ? "어린이보호" : "SCHOOL ZONE";
    return ko ? "과속단속" : "SPEED CAM";
  }
  const xSpdType = num(carrotMan?.xSpdType, null);
  if (xSpdType === 4) return ko ? "구간단속" : "SECTION CAM";
  if (xSpdType === 22) return ko ? "어린이보호" : "SCHOOL ZONE";
  if ((num(carrotMan?.xSpdDist, 0) || 0) > 0) return ko ? "과속단속" : "SPEED CAM";
  return ko ? "제한속도" : "SPEED LIMIT";
}

function resolveGearLetter(gearShifter) {
  const raw = String(gearShifter || "drive").toLowerCase();
  if (raw.startsWith("p")) return "P";
  if (raw.startsWith("r")) return "R";
  if (raw.startsWith("n")) return "N";
  return "D";
}

export function extractTeslaHudModel(providerSnapshot, options = {}) {
  const hud = providerSnapshot?.hudState || {};
  const ov = providerSnapshot?.overlayState || {};
  const liveServices = providerSnapshot?.liveServices || {};
  const car = hud.carState || {};
  const ctrl = hud.controlsState || {};
  const sd = hud.selfdriveState || {};
  const lp = hud.longitudinalPlan || {};
  const cm = hud.carrotMan || {};
  const dev = hud.deviceState || {};
  const navi = ov.carrotNavi || hud.carrotNavi || {};
  const navInst = hud.navInstructionCarrot || liveServices.navInstructionCarrot || {};
  const model = ov.modelV2 || {};
  const radar = ov.radarState || {};
  const lat = ov.lateralPlan || {};
  const wvState = liveServices.worldViewState || hud.worldViewState || null;
  const wvPlan = liveServices.worldViewPlan || hud.worldViewPlan || null;
  const nooAux = liveServices.nooAux || hud.nooAux || null;

  const isMetric = options.isMetric !== false;
  const lang = options.lang || "ko";
  const hasLiveData = Boolean(
    hud.carState || hud.controlsState || ov.modelV2 || hud.carrotMan || ov.carrotNavi,
  );

  const vEgoMps = Math.max(0, num(car.vEgo, 0));
  const speedClusterRaw = num(car.vEgoCluster, null);
  const speedKph = speedClusterRaw !== null && speedClusterRaw > 0.2
    ? (speedClusterRaw > 3.0 ? speedClusterRaw : speedClusterRaw * MPS_TO_KPH)
    : vEgoMps * MPS_TO_KPH;
  const speedDisp = isMetric ? speedKph : speedKph * KPH_TO_MPH;

  const cruiseRaw = num(car.vCruiseCluster, num(ctrl.vCruiseCluster, num(cm.vCruiseTarget, null)));
  const cruiseKph = cruiseRaw !== null && cruiseRaw > 0 && cruiseRaw < 250 ? cruiseRaw : null;
  const cruiseDisp = cruiseKph !== null ? (isMetric ? cruiseKph : cruiseKph * KPH_TO_MPH) : null;

  const engaged = Boolean(sd.enabled ?? ctrl.enabled ?? (num(car.carrotCruise, 0) > 0));
  const latActive = Boolean(engaged || ctrl.activeLaneLine || ov.carControl?.latActive);
  const braking = Boolean(car.brakeLights || (num(car.aEgo, 0) < -0.55) || lp.shouldStop);
  const accelMps2 = num(car.aEgo, 0);
  const steeringDeg = num(car.steeringAngleDeg, 0);

  let gap = 3;
  const tf = num(lp.tFollow, num(cm.tFollow, null));
  if (tf !== null && tf > 0.4) {
    if (tf <= 1.15) gap = 1;
    else if (tf <= 1.45) gap = 2;
    else if (tf <= 1.75) gap = 3;
    else gap = 4;
  } else if (num(cm.desiredDistance, null) !== null) {
    gap = clamp(Math.round(num(cm.desiredDistance, 3)), 1, 4);
  }

  const naviSpeed = navi.speed || null;
  const roadLimitKph = (naviSpeed?.sdiPresent && num(naviSpeed.sdiSpeedLimitKph, 0) > 0)
    ? num(naviSpeed.sdiSpeedLimitKph)
    : (naviSpeed?.roadLimitValid && num(naviSpeed.roadLimitKph, 0) > 0)
      ? num(naviSpeed.roadLimitKph)
      : (num(cm.xSpdLimit, 0) > 0 ? num(cm.xSpdLimit) : (num(cm.nRoadLimitSpeed, 0) > 0 ? num(cm.nRoadLimitSpeed) : null));
  const sdiDistM = (naviSpeed?.sdiPresent && num(naviSpeed.sdiDistanceM, 0) > 0)
    ? num(naviSpeed.sdiDistanceM)
    : (naviSpeed?.sectionActive && num(naviSpeed.sectionRemainingDistanceM, 0) > 0)
      ? Math.round(num(naviSpeed.sectionRemainingDistanceM))
      : (num(cm.xSpdDist, 0) > 0 ? Math.round(num(cm.xSpdDist)) : null);

  let light = { red: false, yellow: false, green: false, leftArrow: false };
  const nooL = num(nooAux?.lightState, 0);
  const sig = navi.signal || null;
  const ts = num(lp.trafficState, num(cm.trafficState, 0));
  if (nooL > 0) {
    light = { red: nooL === 1, yellow: nooL === 3, green: nooL === 2, leftArrow: Boolean(nooAux?.leftArrow) };
  } else if (sig?.visible && (sig.redOn || sig.greenOn || sig.leftOn)) {
    light = { red: Boolean(sig.redOn), yellow: false, green: Boolean(sig.greenOn), leftArrow: Boolean(sig.leftOn) };
  } else if (ts === 1) {
    light.red = true;
  } else if (ts === 2) {
    light.green = true;
  } else if (ts === 3) {
    light.yellow = true;
  }

  const naviLane = navi.lane || null;
  let lanesBar = null;
  if (naviLane?.present && Array.isArray(naviLane.available) && naviLane.available.length > 0) {
    const count = clamp(num(naviLane.count, naviLane.available.length), 1, 7);
    const items = [];
    for (let i = 0; i < count; i += 1) {
      const code = num(naviLane.available[i], 0);
      items.push({ recommended: code > 0, turnCode: code > 0 ? code : 2 });
    }
    lanesBar = { count, currentIndex: Math.floor(count / 2), items };
  }

  const g1 = navi.guidanceFirst || navi.guidance || null;
  const g2 = navi.guidanceSecond || null;
  let tbt = null;
  if (g1?.present && (num(g1.distanceM, 0) > 0 || g1.roadName || g1.mainText)) {
    tbt = {
      turnType: num(g1.turnType, 11),
      distanceM: Math.max(0, num(g1.distanceM, 0)),
      text: (g1.mainText || g1.roadName || "").trim(),
      next: g2?.present && num(g2.distanceM, 0) > 0
        ? { turnType: num(g2.turnType, 11), distanceM: num(g2.distanceM, 0) }
        : null,
    };
  } else if (num(cm.xDistToTurn, 0) > 0 || navInst?.mainText) {
    tbt = {
      turnType: num(cm.xTurnInfo, 11),
      distanceM: Math.max(0, num(cm.xDistToTurn, 0)),
      text: String(navInst?.mainText || cm.szPosRoadName || "").trim(),
      next: null,
    };
  }

  const route = navi.route || null;
  let eta = null;
  if (route?.present && (num(route.remainingDistanceM, 0) > 0 || num(route.remainingTimeSec, 0) > 0)) {
    eta = {
      remainingDistanceM: Math.max(0, num(route.remainingDistanceM, 0)),
      remainingTimeSec: Math.max(0, num(route.remainingTimeSec, 0)),
    };
  }

  const posX = Array.isArray(model?.position?.x) ? model.position.x : null;
  const posY = Array.isArray(model?.position?.y) ? model.position.y : null;
  const curvature = clamp(
    num(ctrl.desiredCurvature, num(ctrl.curvature, -(steeringDeg * 0.00025))),
    -0.035,
    0.035,
  );

  const stopLineM = num(nooAux?.stopLineM, null)
    ?? ((num(lp.xStop, 0) > 2.5 && num(lp.xStop, 0) < 68) ? num(lp.xStop) : null);
  const crosswalkM = num(nooAux?.crosswalkM, null)
    ?? (stopLineM !== null ? stopLineM + 2.5 : null);

  const vehicles = [];
  const pushVehicle = (xFwd, yRight, kind, primary, speedKphVal) => {
    if (!Number.isFinite(xFwd) || !Number.isFinite(yRight) || xFwd < 2.8 || xFwd > 92 || Math.abs(yRight) > 14) {
      return;
    }
    for (const v of vehicles) {
      if (Math.hypot(v.x - xFwd, v.y - yRight) < 2.6) {
        if (primary) v.primary = true;
        return;
      }
    }
    vehicles.push({ x: xFwd, y: yRight, kind, primary: Boolean(primary), speedKph: speedKphVal });
  };

  if (radar?.leadOne?.status) {
    pushVehicle(num(radar.leadOne.dRel), -num(radar.leadOne.yRel, 0), "car", true, num(radar.leadOne.vLead, 0) * MPS_TO_KPH);
  }
  if (radar?.leadTwo?.status) {
    pushVehicle(num(radar.leadTwo.dRel), -num(radar.leadTwo.yRel, 0), "car", false, num(radar.leadTwo.vLead, 0) * MPS_TO_KPH);
  }
  if (radar?.leadLeft?.status) {
    pushVehicle(num(radar.leadLeft.dRel), -num(radar.leadLeft.yRel, 0), "car", false, num(radar.leadLeft.vLead, 0) * MPS_TO_KPH);
  }
  if (radar?.leadRight?.status) {
    pushVehicle(num(radar.leadRight.dRel), -num(radar.leadRight.yRel, 0), "car", false, num(radar.leadRight.vLead, 0) * MPS_TO_KPH);
  }
  if (Array.isArray(model.leadsV3)) {
    for (let i = 0; i < model.leadsV3.length; i += 1) {
      const ld = model.leadsV3[i];
      if ((num(ld?.prob, 0) || 0) < 0.45) continue;
      const lx = Array.isArray(ld.x) ? num(ld.x[0]) : num(ld.x);
      const ly = Array.isArray(ld.y) ? num(ld.y[0], 0) : num(ld.y, 0);
      const lv = Array.isArray(ld.v) ? num(ld.v[0], 0) : num(ld.v, 0);
      pushVehicle(lx, ly, "car", i === 0 && vehicles.length === 0, lv * MPS_TO_KPH);
    }
  }
  const tracks = Array.isArray(ov.liveTracks?.points)
    ? ov.liveTracks.points
    : (Array.isArray(ov.liveTracks) ? ov.liveTracks : []);
  for (const pt of tracks) {
    if (vehicles.length >= 12) break;
    const dx = num(pt?.dRel);
    const dy = -num(pt?.yRel, 0);
    if (dx !== null && dx > 4.0 && dx < 72.0) pushVehicle(dx, dy, "car", false, null);
  }

  const wvActive = Boolean(wvState?.active || wvPlan?.active);
  const wvConnected = Boolean(wvState?.connected || wvActive);
  const wvIntent = num(wvPlan?.intent, 0);
  const wvAlign = num(wvState?.alignState, 2);
  const batteryPct = num(car.fuelGauge, null);
  const cpuTemps = Array.isArray(dev.cpuTempC) ? dev.cpuTempC : [];
  const tempC = cpuTemps.length ? num(cpuTemps[0], null) : null;

  return {
    hasLiveData,
    isMetric,
    lang,
    gear: resolveGearLetter(car.gearShifter),
    speedDisp,
    cruiseDisp,
    engaged,
    latActive,
    braking,
    accelMps2,
    steeringDeg,
    gap,
    leftBlinker: Boolean(car.leftBlinker),
    rightBlinker: Boolean(car.rightBlinker),
    leftBlindspot: Boolean(car.leftBlindspot),
    rightBlindspot: Boolean(car.rightBlindspot),
    roadLimitKph,
    sdiDistM,
    sdiLabel: resolveSdiLabel(naviSpeed, cm, lang),
    light,
    lanesBar,
    tbt,
    eta,
    posX,
    posY,
    curvature,
    stopLineM,
    crosswalkM,
    vehicles,
    fcw: Boolean(lp.fcw || radar?.leadOne?.fcw),
    laneChangeDir: String(lat?.laneChangeDirection || "none"),
    wvActive,
    wvConnected,
    wvIntent,
    wvAlign,
    batteryPct,
    tempC,
    clockOverride: null,
  };
}

export function createDemoTeslaHudModel(options = {}) {
  return {
    hasLiveData: true,
    isMetric: options.isMetric !== false,
    lang: options.lang || "ko",
    gear: "D",
    speedDisp: options.speedDisp ?? 0,
    cruiseDisp: options.cruiseDisp ?? 80,
    engaged: true,
    latActive: true,
    braking: (options.speedDisp ?? 0) < 2,
    accelMps2: options.accelMps2 ?? ((options.speedDisp ?? 0) < 2 ? -1.1 : 1.45),
    steeringDeg: options.steeringDeg ?? -6,
    gap: 3,
    leftBlinker: Boolean(options.leftBlinker),
    rightBlinker: false,
    leftBlindspot: false,
    rightBlindspot: false,
    roadLimitKph: options.roadLimitKph ?? 60,
    sdiDistM: options.sdiDistM ?? 280,
    sdiLabel: options.sdiLabel ?? "과속단속",
    light: options.light ?? { red: true, yellow: false, green: false, leftArrow: false },
    lanesBar: {
      count: 5,
      currentIndex: 1,
      items: [
        { recommended: true, turnCode: 1 },
        { recommended: true, turnCode: 3 },
        { recommended: false, turnCode: 2 },
        { recommended: false, turnCode: 2 },
        { recommended: false, turnCode: 4 },
      ],
    },
    tbt: {
      turnType: 12,
      distanceM: 350,
      text: "강변북로 구리 방면",
      next: { turnType: 13, distanceM: 800 },
    },
    eta: { remainingDistanceM: 19900, remainingTimeSec: 1800 },
    posX: null,
    posY: null,
    curvature: options.curvature ?? 0.0,
    stopLineM: options.stopLineM !== undefined ? options.stopLineM : 15.0,
    crosswalkM: options.crosswalkM !== undefined ? options.crosswalkM : 17.5,
    vehicles: [
      { x: 26, y: 0.0, kind: "car", primary: true, speedKph: 0 },
      { x: 36, y: -3.5, kind: "truck", primary: false, speedKph: 0 },
      { x: 23, y: 3.2, kind: "motorcycle", primary: false, speedKph: 0 },
      { x: 18, y: -4.2, kind: "pedestrian", primary: false, speedKph: 0 },
      { x: 46, y: 3.4, kind: "car", primary: false, speedKph: 10 },
    ],
    fcw: false,
    laneChangeDir: options.wvIntent === 1 ? "left" : "none",
    wvActive: true,
    wvConnected: true,
    wvIntent: options.wvIntent ?? 0,
    wvAlign: 0,
    batteryPct: options.batteryPct ?? 18,
    tempC: options.tempC ?? 12,
    clockOverride: options.clockOverride || null,
  };
}

export function createTeslaWorldViewRenderer({ canvas, target = globalThis } = {}) {
  const ctx = canvas?.getContext?.("2d");
  if (!ctx) return null;

  const anim = { speed: 0, steer: 0, curv: 0, accel: 0, lastTimeMs: 0 };

  function evalCenterX(model, yFwd) {
    if (model.posX && model.posY && model.posX.length >= 2 && model.posX.length === model.posY.length) {
      const xs = model.posX;
      const ys = model.posY;
      if (yFwd <= xs[0]) return -ys[0];
      for (let i = 0; i < xs.length - 1; i += 1) {
        const x0 = xs[i];
        const x1 = xs[i + 1];
        if (yFwd <= x1 && Math.abs(x1 - x0) > 1e-3) {
          const t = clamp((yFwd - x0) / (x1 - x0), 0, 1);
          return -(ys[i] + (ys[i + 1] - ys[i]) * t);
        }
      }
      return -ys[ys.length - 1];
    }
    return 0.5 * anim.curv * yFwd * yFwd;
  }

  function makeProjector(w, h, wideMode) {
    // Slightly shifted center-left on wide displays so the unified Tesla Nav Card on right never crowds the road
    const cx = wideMode ? w * 0.485 : w * 0.49;
    const horizonY = wideMode ? h * 0.19 : h * 0.23;
    const roadBottomY = h * 0.99;
    const camY = -7.8;
    const camZ = wideMode ? 4.45 : 4.75;
    const focalY = (roadBottomY - horizonY) * (wideMode ? 2.02 : 2.12);
    const focalX = focalY * (wideMode ? 0.96 : 0.88);
    return {
      cx,
      horizonY,
      project(xRight, yFwd, zUp = 0) {
        const dy = yFwd - camY;
        if (dy <= 0.6) return null;
        const inv = 1 / dy;
        return {
          x: cx + xRight * focalX * inv,
          y: horizonY + (camZ - zUp) * focalY * inv,
          scale: focalX * inv,
          dy,
        };
      },
    };
  }

  function drawQuad3D(proj, pts3d, fillStyle) {
    const pts = [];
    for (const p of pts3d) {
      const sp = proj.project(p[0], p[1], p[2] || 0);
      if (!sp) return;
      pts.push(sp);
    }
    ctx.fillStyle = fillStyle;
    ctx.beginPath();
    ctx.moveTo(pts[0].x, pts[0].y);
    ctx.lineTo(pts[1].x, pts[1].y);
    ctx.lineTo(pts[2].x, pts[2].y);
    ctx.lineTo(pts[3].x, pts[3].y);
    ctx.closePath();
    ctx.fill();
  }

  function drawRoadScene(model, w, h, wideMode, nowSec) {
    const proj = makeProjector(w, h, wideMode);
    const laneW = 3.5;
    const halfRoad = laneW * 3.1;

    // 1. Tesla deep graphite + soft cool-twilight atmospheric horizon glow
    const bgGrad = ctx.createLinearGradient(0, 0, 0, h);
    bgGrad.addColorStop(0, "#090c12");
    bgGrad.addColorStop(0.20, "#121b2d");
    bgGrad.addColorStop(0.36, "#0d121c");
    bgGrad.addColorStop(1, "#090c12");
    ctx.fillStyle = bgGrad;
    ctx.fillRect(0, 0, w, h);

    // 2. Sculpted matte dark-slate asphalt fading seamlessly into horizon
    const bands = [
      [-4, 15, "#151a23"],
      [15, 32, "#131821"],
      [32, 54, "#10151e"],
      [54, 82, "#0d111a"],
      [82, 120, "#0a0e16"],
    ];
    for (const [y0, y1, col] of bands) {
      const cx0 = evalCenterX(model, Math.max(0, y0));
      const cx1 = evalCenterX(model, y1);
      drawQuad3D(proj, [
        [cx0 - halfRoad, y0, 0],
        [cx0 + halfRoad, y0, 0],
        [cx1 + halfRoad, y1, 0],
        [cx1 - halfRoad, y1, 0],
      ], col);
    }

    // 3. Target-lane soft cyan-blue highlight carpet during lane change intent
    const lcDir = (model.wvIntent === 1 || model.leftBlinker) ? -1
      : ((model.wvIntent === 2 || model.rightBlinker) ? 1 : 0);
    if (lcDir !== 0) {
      const steps = 18;
      const dy = 38 / steps;
      const hw = laneW * 0.44;
      for (let i = 0; i < steps; i += 1) {
        const t = i / steps;
        const y0 = 4 + dy * i;
        const y1 = y0 + dy;
        const a = Math.max(0, 0.24 * (1 - t * t));
        const x0 = evalCenterX(model, y0) + lcDir * laneW;
        const x1 = evalCenterX(model, y1) + lcDir * laneW;
        drawQuad3D(proj, [
          [x0 - hw, y0, 0.008],
          [x0 + hw, y0, 0.008],
          [x1 + hw, y1, 0.008],
          [x1 - hw, y1, 0.008],
        ], `rgba(56,142,255,${a.toFixed(3)})`);
      }
    }

    // 4. Clean Tesla lane lines (double yellow median, cool silver-white ego edges, subtle outer lanes)
    const scroll = ((anim.speed / 3.6) * nowSec * 0.42) % 11.0;
    const drawRibbon = (yStart, yEnd, steps, halfW, rgb, baseAlpha, dashed, xAt) => {
      const dy = (yEnd - yStart) / steps;
      for (let i = 0; i < steps; i += 1) {
        const y0 = yStart + dy * i;
        const y1 = y0 + dy;
        if (dashed && (((y0 + scroll) % 11.0) + 11.0) % 11.0 > 4.4) continue;
        const fade = y0 < 38 ? 1 : clamp(1 - (y0 - 38) / Math.max(1, yEnd - 38), 0, 1);
        const a = baseAlpha * fade;
        if (a < 0.03) continue;
        const x0 = xAt(y0);
        const x1 = xAt(y1);
        drawQuad3D(proj, [
          [x0 - halfW, y0, 0.012],
          [x0 + halfW, y0, 0.012],
          [x1 + halfW, y1, 0.012],
          [x1 - halfW, y1, 0.012],
        ], `rgba(${rgb},${a.toFixed(3)})`);
      }
    };

    for (const d of [-0.13, 0.13]) {
      drawRibbon(-4, 108, 42, 0.056, "232,182,58", 0.86, false, (y) => evalCenterX(model, y) - 1.5 * laneW + d);
    }
    drawRibbon(-4, 108, 44, 0.068, "196,214,240", 0.82, true, (y) => evalCenterX(model, y) - 0.5 * laneW);
    drawRibbon(-4, 108, 44, 0.068, "196,214,240", 0.82, true, (y) => evalCenterX(model, y) + 0.5 * laneW);
    drawRibbon(-4, 102, 38, 0.062, "120,136,162", 0.48, true, (y) => evalCenterX(model, y) + 1.5 * laneW);
    drawRibbon(-4, 96, 32, 0.055, "96,110,134", 0.34, false, (y) => evalCenterX(model, y) + 2.5 * laneW);

    // 5. Stop line (illuminates vibrant coral-red on ego lane during red signal) & crosswalk
    if (model.stopLineM !== null && model.stopLineM >= 3 && model.stopLineM <= 72) {
      const d = model.stopLineM;
      const cx = evalCenterX(model, d);
      drawQuad3D(proj, [
        [cx - laneW * 2.2, d - 0.18, 0.015],
        [cx + laneW * 2.2, d - 0.18, 0.015],
        [cx + laneW * 2.2, d + 0.18, 0.015],
        [cx - laneW * 2.2, d + 0.18, 0.015],
      ], "rgba(176,188,206,0.82)");
      if (model.light.red) {
        drawQuad3D(proj, [
          [cx - laneW * 0.54, d - 0.46, 0.018],
          [cx + laneW * 0.54, d - 0.46, 0.018],
          [cx + laneW * 0.54, d + 0.46, 0.018],
          [cx - laneW * 0.54, d + 0.46, 0.018],
        ], "rgba(245,68,62,0.34)");
        drawQuad3D(proj, [
          [cx - laneW * 0.50, d - 0.22, 0.020],
          [cx + laneW * 0.50, d - 0.22, 0.020],
          [cx + laneW * 0.50, d + 0.22, 0.020],
          [cx - laneW * 0.50, d + 0.22, 0.020],
        ], "rgba(255,74,66,0.96)");
      }
    }
    if (model.crosswalkM !== null && model.crosswalkM >= 4 && model.crosswalkM <= 78) {
      const d = model.crosswalkM;
      const cx = evalCenterX(model, d);
      for (let k = -6; k <= 6; k += 1) {
        const sx = cx + k * 1.15;
        drawQuad3D(proj, [
          [sx - 0.26, d, 0.014],
          [sx + 0.26, d, 0.014],
          [sx + 0.26, d + 3.2, 0.014],
          [sx - 0.26, d + 3.2, 0.014],
        ], "rgba(156,168,188,0.68)");
      }
    }

    // 6. Subtle floor directional arrows
    if (model.lanesBar?.items?.length) {
      const y = 13.0;
      const egoIdx = model.lanesBar.currentIndex;
      for (let i = 0; i < model.lanesBar.items.length; i += 1) {
        const rel = i - egoIdx;
        if (Math.abs(rel) > 2.2) continue;
        drawFloorArrow3D(proj, evalCenterX(model, y) + rel * laneW, y, model.lanesBar.items[i].turnCode);
      }
    }

    // 7. Signature Tesla FSD Single-Spline Cyan-Blue Trajectory "Tentacle"
    let maxY = 52.0;
    for (const v of model.vehicles) {
      if (v.primary && v.x > 3.5) maxY = Math.min(maxY, Math.max(8.0, v.x - 2.3));
    }
    if (model.stopLineM !== null && (model.light.red || model.braking) && model.stopLineM > 7) {
      maxY = Math.min(maxY, model.stopLineM - 0.15);
    }
    const yStart = 6.5;
    if (maxY > yStart + 1.0) {
      const beamRgb = !model.engaged
        ? ["76,102,138", "124,156,196", "184,208,236"]
        : model.fcw
          ? ["210,48,42", "248,74,64", "255,204,192"]
          : ["28,108,232", "58,154,255", "180,236,255"];
      const layers = [
        [2.20, beamRgb[0], 0.24],
        [1.00, beamRgb[1], 0.80],
        [0.40, beamRgb[2], 0.94],
      ];
      const steps = 30;
      const dy = (maxY - yStart) / steps;
      const baseHW = 0.48;
      const lcShift = lcDir * laneW;
      const pathX = (y) => {
        const t = clamp((y - yStart) / 28.0, 0, 1);
        const s = t * t * (3 - 2 * t);
        return evalCenterX(model, y) + lcShift * s;
      };
      for (const [scaleW, rgb, alphaMax] of layers) {
        for (let i = 0; i < steps; i += 1) {
          const t0 = i / steps;
          const t1 = (i + 1) / steps;
          const y0 = yStart + dy * i;
          const y1 = y0 + dy;
          const pulse = 0.88 + 0.12 * Math.sin(y0 * 0.28 - nowSec * 4.5);
          const a = Math.max(0, 1 - t0 * t0 * 0.82) * alphaMax * pulse;
          if (a < 0.02) continue;
          const hw0 = baseHW * scaleW * (1 - 0.36 * t0);
          const hw1 = baseHW * scaleW * (1 - 0.36 * t1);
          const x0 = pathX(y0);
          const x1 = pathX(y1);
          drawQuad3D(proj, [
            [x0 - hw0, y0, 0.022],
            [x0 + hw0, y0, 0.022],
            [x1 + hw1, y1, 0.022],
            [x1 - hw1, y1, 0.022],
          ], `rgba(${rgb},${a.toFixed(3)})`);
        }
      }
    }

    // 8. Depth-sorted surrounding vehicles & 3D overhead traffic light gantry
    const sorted = [...model.vehicles].sort((a, b) => b.x - a.x);
    for (const v of sorted) drawSurroundingAgent3D(proj, model, v);
    drawOverheadTrafficLight3D(proj, model);

    // 9. Studio-Lit Ego EV planted cleanly low-center (100% unobstructed — no bottom pill!)
    drawEgoCar3D(proj, model, nowSec);

    // 10. Soft top horizon fog fade (no harsh side curtains!)
    const topGrad = ctx.createLinearGradient(0, 0, 0, proj.horizonY + h * 0.09);
    topGrad.addColorStop(0, "rgba(9,12,18,0.92)");
    topGrad.addColorStop(0.6, "rgba(12,17,28,0.45)");
    topGrad.addColorStop(1, "rgba(9,12,18,0)");
    ctx.fillStyle = topGrad;
    ctx.fillRect(0, 0, w, proj.horizonY + h * 0.09);
  }

  function drawOverheadTrafficLight3D(proj, model) {
    const l = model.light;
    if (!l.red && !l.yellow && !l.green && !l.leftArrow) return;
    const d = (model.stopLineM !== null && model.stopLineM >= 8 && model.stopLineM <= 62)
      ? model.stopLineM
      : 28.0;
    const cxWorld = evalCenterX(model, d);
    const p = proj.project(cxWorld, d, 4.7);
    if (!p) return;
    const wPx = Math.max(44, p.scale * 2.25);
    const hPx = Math.max(18, p.scale * 0.72);
    ctx.save();
    // Subtle vertical suspension strut fading upward
    ctx.strokeStyle = "rgba(70,82,104,0.65)";
    ctx.lineWidth = Math.max(1.5, wPx * 0.035);
    ctx.beginPath();
    ctx.moveTo(p.x, p.y - hPx * 0.5);
    ctx.lineTo(p.x, p.y - hPx * 2.2);
    ctx.stroke();

    // Sleek dark suspended gantry housing
    roundRectPath(ctx, p.x - wPx * 0.5, p.y - hPx * 0.5, wPx, hPx, hPx * 0.45);
    ctx.fillStyle = "#161b25";
    ctx.fill();
    ctx.strokeStyle = "rgba(92,108,136,0.65)";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    const r = hPx * 0.30;
    const lenses = [
      [p.x - wPx * 0.28, l.red, "#ff3e3a"],
      [p.x, l.yellow, "#ffcc2a"],
      [p.x + wPx * 0.28, l.green || l.leftArrow, "#30e072"],
    ];
    for (const [lx, active, col] of lenses) {
      ctx.save();
      if (active) {
        ctx.shadowColor = col;
        ctx.shadowBlur = 14;
        ctx.fillStyle = col;
      } else {
        ctx.fillStyle = "#2d3442";
      }
      ctx.beginPath();
      ctx.arc(lx, p.y, r, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
    }
    ctx.restore();
  }

  function drawFloorArrow3D(proj, cx, y, code) {
    const bits = decodeLaneTurnBits(code);
    const col = "rgba(130,146,172,0.52)";
    drawQuad3D(proj, [
      [cx - 0.12, y - 1.4, 0.018],
      [cx + 0.12, y - 1.4, 0.018],
      [cx + 0.12, y + 1.2, 0.018],
      [cx - 0.12, y + 1.2, 0.018],
    ], col);
    const tri = (a, b, c) => {
      const pa = proj.project(a[0], a[1], 0.019);
      const pb = proj.project(b[0], b[1], 0.019);
      const pc = proj.project(c[0], c[1], 0.019);
      if (!pa || !pb || !pc) return;
      ctx.fillStyle = col;
      ctx.beginPath();
      ctx.moveTo(pa.x, pa.y);
      ctx.lineTo(pb.x, pb.y);
      ctx.lineTo(pc.x, pc.y);
      ctx.closePath();
      ctx.fill();
    };
    if (bits.straight) tri([cx, y + 2.55], [cx - 0.48, y + 1.15], [cx + 0.48, y + 1.15]);
    if (bits.left) {
      drawQuad3D(proj, [
        [cx - 0.72, y + 0.55, 0.018],
        [cx + 0.10, y + 0.55, 0.018],
        [cx + 0.10, y + 0.96, 0.018],
        [cx - 0.72, y + 0.96, 0.018],
      ], col);
      tri([cx - 1.22, y + 0.76], [cx - 0.58, y + 1.44], [cx - 0.58, y + 0.08]);
    }
    if (bits.right) {
      drawQuad3D(proj, [
        [cx - 0.10, y + 0.55, 0.018],
        [cx + 0.72, y + 0.55, 0.018],
        [cx + 0.72, y + 0.96, 0.018],
        [cx - 0.10, y + 0.96, 0.018],
      ], col);
      tri([cx + 1.22, y + 0.76], [cx + 0.58, y + 0.08], [cx + 0.58, y + 1.44]);
    }
  }

  function drawSurroundingAgent3D(proj, model, v) {
    const base = proj.project(evalCenterX(model, v.x) + v.y, v.x, 0.0);
    if (!base) return;
    const fade = clamp(1 - Math.max(0, v.x - 30) / 64, 0.34, 0.98);
    ctx.save();
    ctx.globalAlpha = fade;
    const s = base.scale;

    // Subtle Tesla cyan floor halo under primary tracked lead vehicle
    if (v.primary) {
      const rw = Math.max(18, s * 2.65);
      const rh = Math.max(6, s * 0.62);
      const g = ctx.createRadialGradient(base.x, base.y, rw * 0.1, base.x, base.y, rw * 0.62);
      g.addColorStop(0, "rgba(74,168,255,0.48)");
      g.addColorStop(1, "rgba(74,168,255,0)");
      ctx.fillStyle = g;
      ctx.beginPath();
      ctx.ellipse(base.x, base.y, rw * 0.62, rh, 0, 0, Math.PI * 2);
      ctx.fill();
    }

    if (v.kind === "pedestrian") {
      const h = Math.max(10, s * 1.72);
      const w = Math.max(4, s * 0.50);
      ctx.fillStyle = "rgba(0,0,0,0.45)";
      ctx.beginPath();
      ctx.ellipse(base.x, base.y, w * 0.6, h * 0.08, 0, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = "#b0bccf";
      ctx.beginPath();
      ctx.arc(base.x, base.y - h * 0.88, Math.max(2.2, w * 0.28), 0, Math.PI * 2);
      ctx.fill();
      roundRectPath(ctx, base.x - w * 0.36, base.y - h * 0.76, w * 0.72, h * 0.42, w * 0.18);
      ctx.fill();
      ctx.fillRect(base.x - w * 0.26, base.y - h * 0.34, w * 0.18, h * 0.34);
      ctx.fillRect(base.x + w * 0.08, base.y - h * 0.34, w * 0.18, h * 0.34);
      ctx.restore();
      return;
    }

    if (v.kind === "motorcycle") {
      const h = Math.max(10, s * 1.55);
      const w = Math.max(5, s * 0.74);
      ctx.fillStyle = "rgba(0,0,0,0.5)";
      ctx.beginPath();
      ctx.ellipse(base.x, base.y, w * 0.65, h * 0.10, 0, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = "#8e9bb0";
      roundRectPath(ctx, base.x - w * 0.34, base.y - h * 0.55, w * 0.68, h * 0.52, w * 0.22);
      ctx.fill();
      ctx.fillStyle = "#b4c0d4";
      roundRectPath(ctx, base.x - w * 0.28, base.y - h * 0.84, w * 0.56, h * 0.36, w * 0.2);
      ctx.fill();
      ctx.beginPath();
      ctx.arc(base.x, base.y - h * 0.94, Math.max(2.5, w * 0.24), 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
      return;
    }

    if (v.kind === "truck") {
      const w = Math.max(14, s * 2.48);
      const h = Math.max(16, s * 2.75);
      ctx.fillStyle = "rgba(0,0,0,0.55)";
      ctx.beginPath();
      ctx.ellipse(base.x, base.y + h * 0.02, w * 0.58, h * 0.08, 0, 0, Math.PI * 2);
      ctx.fill();
      const grad = ctx.createLinearGradient(base.x, base.y - h, base.x, base.y);
      grad.addColorStop(0, "#b4c0d2");
      grad.addColorStop(0.7, "#7a869a");
      grad.addColorStop(1, "#384050");
      ctx.fillStyle = grad;
      roundRectPath(ctx, base.x - w * 0.5, base.y - h, w, h * 0.92, Math.max(2, w * 0.06));
      ctx.fill();
      ctx.fillStyle = "#1d222c";
      ctx.fillRect(base.x - w * 0.48, base.y - h * 0.14, w * 0.96, h * 0.12);
      ctx.fillStyle = "#e83c3c";
      ctx.fillRect(base.x - w * 0.44, base.y - h * 0.12, w * 0.14, Math.max(2, h * 0.05));
      ctx.fillRect(base.x + w * 0.30, base.y - h * 0.12, w * 0.14, Math.max(2, h * 0.05));
      ctx.restore();
      return;
    }

    // Matte studio-lit Tesla-style sedan/SUV
    const w = Math.max(11, s * 1.98);
    const h = Math.max(8, s * 1.38);
    ctx.fillStyle = "rgba(0,0,0,0.62)";
    ctx.beginPath();
    ctx.ellipse(base.x, base.y + h * 0.03, w * 0.56, h * 0.14, 0, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = "#10141c";
    ctx.fillRect(base.x - w * 0.46, base.y - h * 0.22, w * 0.16, h * 0.22);
    ctx.fillRect(base.x + w * 0.30, base.y - h * 0.22, w * 0.16, h * 0.22);
    const bodyGrad = ctx.createLinearGradient(base.x, base.y - h, base.x, base.y);
    bodyGrad.addColorStop(0, v.primary ? "#dce4f2" : "#a0acc0");
    bodyGrad.addColorStop(0.55, v.primary ? "#9aa7bc" : "#6c778c");
    bodyGrad.addColorStop(1, "#2c3342");
    ctx.fillStyle = bodyGrad;
    roundRectPath(ctx, base.x - w * 0.50, base.y - h * 0.62, w, h * 0.54, Math.max(2, w * 0.12));
    ctx.fill();
    ctx.beginPath();
    ctx.moveTo(base.x - w * 0.40, base.y - h * 0.58);
    ctx.lineTo(base.x - w * 0.30, base.y - h * 0.98);
    ctx.lineTo(base.x + w * 0.30, base.y - h * 0.98);
    ctx.lineTo(base.x + w * 0.40, base.y - h * 0.58);
    ctx.closePath();
    ctx.fill();
    ctx.fillStyle = "#141a24";
    ctx.beginPath();
    ctx.moveTo(base.x - w * 0.33, base.y - h * 0.61);
    ctx.lineTo(base.x - w * 0.26, base.y - h * 0.90);
    ctx.lineTo(base.x + w * 0.26, base.y - h * 0.90);
    ctx.lineTo(base.x + w * 0.33, base.y - h * 0.61);
    ctx.closePath();
    ctx.fill();
    ctx.fillStyle = v.primary ? "#ff4240" : "#cf3a3a";
    ctx.fillRect(base.x - w * 0.44, base.y - h * 0.46, w * 0.20, Math.max(2, h * 0.08));
    ctx.fillRect(base.x + w * 0.24, base.y - h * 0.46, w * 0.20, Math.max(2, h * 0.08));
    ctx.restore();
  }

  function drawEgoCar3D(proj, model, nowSec) {
    const rear = proj.project(0, 1.9, 0);
    const front = proj.project(0, 6.2, 0);
    if (!rear || !front) return;

    const rw = rear.scale * 2.02;
    const fw = front.scale * 1.84;
    const hPx = rear.scale * 1.44;
    const cx = rear.x;
    const by = rear.y;
    const ty = front.y - front.scale * 0.45;

    ctx.save();
    // Subtle Tesla-blue studio floor aura when FSD / Autopilot active
    if (model.engaged || model.wvActive) {
      const aura = ctx.createRadialGradient(cx, by - hPx * 0.05, rw * 0.12, cx, by - hPx * 0.05, rw * 0.95);
      aura.addColorStop(0, "rgba(56,142,255,0.24)");
      aura.addColorStop(0.6, "rgba(56,142,255,0.08)");
      aura.addColorStop(1, "rgba(56,142,255,0)");
      ctx.fillStyle = aura;
      ctx.beginPath();
      ctx.ellipse(cx, by, rw * 0.98, hPx * 0.36, 0, 0, Math.PI * 2);
      ctx.fill();
    }

    // Blindspot red arcs
    if (model.leftBlindspot) {
      const g = ctx.createRadialGradient(cx - rw * 0.72, by - hPx * 0.3, 4, cx - rw * 0.72, by - hPx * 0.3, rw * 0.55);
      g.addColorStop(0, "rgba(245,68,62,0.62)");
      g.addColorStop(1, "rgba(245,68,62,0)");
      ctx.fillStyle = g;
      ctx.fillRect(cx - rw * 1.4, by - hPx, rw, hPx * 1.2);
    }
    if (model.rightBlindspot) {
      const g = ctx.createRadialGradient(cx + rw * 0.72, by - hPx * 0.3, 4, cx + rw * 0.72, by - hPx * 0.3, rw * 0.55);
      g.addColorStop(0, "rgba(245,68,62,0.62)");
      g.addColorStop(1, "rgba(245,68,62,0)");
      ctx.fillStyle = g;
      ctx.fillRect(cx + rw * 0.4, by - hPx, rw, hPx * 1.2);
    }

    // Ground contact shadow
    const shGrad = ctx.createRadialGradient(cx, by + hPx * 0.04, rw * 0.1, cx, by + hPx * 0.04, rw * 0.68);
    shGrad.addColorStop(0, "rgba(0,0,0,0.92)");
    shGrad.addColorStop(0.65, "rgba(0,0,0,0.52)");
    shGrad.addColorStop(1, "rgba(0,0,0,0)");
    ctx.fillStyle = shGrad;
    ctx.beginPath();
    ctx.ellipse(cx, by + hPx * 0.04, rw * 0.66, hPx * 0.22, 0, 0, Math.PI * 2);
    ctx.fill();

    // Tires
    ctx.fillStyle = "#10141c";
    roundRectPath(ctx, cx - rw * 0.48, by - hPx * 0.24, rw * 0.17, hPx * 0.26, rw * 0.04);
    ctx.fill();
    roundRectPath(ctx, cx + rw * 0.31, by - hPx * 0.24, rw * 0.17, hPx * 0.26, rw * 0.04);
    ctx.fill();

    // Pearl-white studio body shell with cool-blue rim
    const bodyGrad = ctx.createLinearGradient(cx, ty, cx, by);
    bodyGrad.addColorStop(0, "#f2f6fc");
    bodyGrad.addColorStop(0.32, "#e2e9f4");
    bodyGrad.addColorStop(0.65, "#c6d0df");
    bodyGrad.addColorStop(0.86, "#8e99ac");
    bodyGrad.addColorStop(1, "#303846");
    ctx.fillStyle = bodyGrad;
    ctx.beginPath();
    ctx.moveTo(cx - rw * 0.50, by - hPx * 0.16);
    ctx.quadraticCurveTo(cx - rw * 0.53, by - hPx * 0.52, cx - rw * 0.43, by - hPx * 0.72);
    ctx.lineTo(cx - fw * 0.39, ty + hPx * 0.08);
    ctx.quadraticCurveTo(cx, ty - hPx * 0.06, cx + fw * 0.39, ty + hPx * 0.08);
    ctx.lineTo(cx + rw * 0.43, by - hPx * 0.72);
    ctx.quadraticCurveTo(cx + rw * 0.53, by - hPx * 0.52, cx + rw * 0.50, by - hPx * 0.16);
    ctx.quadraticCurveTo(cx, by - hPx * 0.04, cx - rw * 0.50, by - hPx * 0.16);
    ctx.closePath();
    ctx.fill();

    // Side mirrors
    ctx.fillStyle = "#d8e0ec";
    roundRectPath(ctx, cx - fw * 0.54, ty + hPx * 0.18, fw * 0.15, hPx * 0.09, 4);
    ctx.fill();
    roundRectPath(ctx, cx + fw * 0.39, ty + hPx * 0.18, fw * 0.15, hPx * 0.09, 4);
    ctx.fill();

    // Panoramic dark roof & rear glass
    const winGrad = ctx.createLinearGradient(cx, by - hPx * 0.80, cx, by - hPx * 0.50);
    winGrad.addColorStop(0, "#0d121c");
    winGrad.addColorStop(0.5, "#1b2434");
    winGrad.addColorStop(1, "#0d121c");
    ctx.fillStyle = winGrad;
    ctx.beginPath();
    ctx.moveTo(cx - rw * 0.35, by - hPx * 0.78);
    ctx.lineTo(cx + rw * 0.35, by - hPx * 0.78);
    ctx.lineTo(cx + rw * 0.42, by - hPx * 0.52);
    ctx.lineTo(cx - rw * 0.42, by - hPx * 0.52);
    ctx.closePath();
    ctx.fill();

    // Lower diffuser
    ctx.fillStyle = "#1a1f2a";
    ctx.beginPath();
    ctx.moveTo(cx - rw * 0.45, by - hPx * 0.22);
    ctx.lineTo(cx + rw * 0.45, by - hPx * 0.22);
    ctx.lineTo(cx + rw * 0.40, by - hPx * 0.09);
    ctx.lineTo(cx - rw * 0.40, by - hPx * 0.09);
    ctx.closePath();
    ctx.fill();

    // Rear LED brake bar
    const barY = by - hPx * 0.45;
    const barH = Math.max(4, hPx * 0.072);
    ctx.save();
    ctx.shadowColor = model.braking ? "rgba(255,44,48,0.95)" : "rgba(255,48,54,0.55)";
    ctx.shadowBlur = model.braking ? 22 : 10;
    const ledGrad = ctx.createLinearGradient(cx - rw * 0.46, barY, cx + rw * 0.46, barY);
    ledGrad.addColorStop(0, "#ff262c");
    ledGrad.addColorStop(0.5, model.braking ? "#ff645c" : "#ff3c42");
    ledGrad.addColorStop(1, "#ff262c");
    ctx.strokeStyle = ledGrad;
    ctx.lineWidth = barH;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(cx - rw * 0.44, barY + barH * 0.7);
    ctx.quadraticCurveTo(cx - rw * 0.35, barY - barH * 0.3, cx, barY - barH * 0.3);
    ctx.quadraticCurveTo(cx + rw * 0.35, barY - barH * 0.3, cx + rw * 0.44, barY + barH * 0.7);
    ctx.stroke();
    ctx.restore();

    const blinkOn = Math.floor(nowSec * 2.4) % 2 === 0;
    if (model.leftBlinker && blinkOn) {
      ctx.save();
      ctx.shadowColor = "rgba(255,168,24,0.95)";
      ctx.shadowBlur = 14;
      ctx.fillStyle = "#ffac24";
      roundRectPath(ctx, cx - rw * 0.46, barY + barH * 0.85, rw * 0.16, barH * 0.88, 3);
      ctx.fill();
      ctx.restore();
    }
    if (model.rightBlinker && blinkOn) {
      ctx.save();
      ctx.shadowColor = "rgba(255,168,24,0.95)";
      ctx.shadowBlur = 14;
      ctx.fillStyle = "#ffac24";
      roundRectPath(ctx, cx + rw * 0.30, barY + barH * 0.85, rw * 0.16, barH * 0.88, 3);
      ctx.fill();
      ctx.restore();
    }
    ctx.restore();
  }

  function drawTurnArrowVector(turnType, cx, cy, size, color) {
    const t = Number(turnType) || 11;
    const isLeft = [12, 16, 17, 75, 76, 102, 105, 112, 115, 118, 1002, 1006].includes(t);
    const isRight = [13, 19, 6, 43, 73, 74, 101, 104, 111, 114, 117, 123, 124, 1003, 1007].includes(t);
    const w = Math.max(2.6, size * 0.14);
    ctx.save();
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = w;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    if (isLeft) {
      ctx.beginPath();
      ctx.moveTo(cx + size * 0.22, cy + size * 0.44);
      ctx.lineTo(cx + size * 0.22, cy - size * 0.16);
      ctx.lineTo(cx - size * 0.14, cy - size * 0.16);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(cx - size * 0.46, cy - size * 0.16);
      ctx.lineTo(cx - size * 0.12, cy - size * 0.44);
      ctx.lineTo(cx - size * 0.12, cy + size * 0.12);
      ctx.closePath();
      ctx.fill();
    } else if (isRight) {
      ctx.beginPath();
      ctx.moveTo(cx - size * 0.22, cy + size * 0.44);
      ctx.lineTo(cx - size * 0.22, cy - size * 0.16);
      ctx.lineTo(cx + size * 0.14, cy - size * 0.16);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(cx + size * 0.46, cy - size * 0.16);
      ctx.lineTo(cx + size * 0.12, cy - size * 0.44);
      ctx.lineTo(cx + size * 0.12, cy + size * 0.12);
      ctx.closePath();
      ctx.fill();
    } else {
      ctx.beginPath();
      ctx.moveTo(cx, cy + size * 0.44);
      ctx.lineTo(cx, cy - size * 0.14);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(cx, cy - size * 0.46);
      ctx.lineTo(cx - size * 0.26, cy - size * 0.12);
      ctx.lineTo(cx + size * 0.26, cy - size * 0.12);
      ctx.closePath();
      ctx.fill();
    }
    ctx.restore();
  }

  function drawLaneArrow(cx, cy, s, code, color) {
    const bits = decodeLaneTurnBits(code);
    const shaftX = bits.left && !bits.straight && !bits.right
      ? cx + s * 0.08
      : (bits.right && !bits.straight && !bits.left ? cx - s * 0.08 : cx);
    ctx.save();
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = Math.max(2.4, s * 0.072);
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.beginPath();
    ctx.moveTo(shaftX, cy + s * 0.30);
    ctx.lineTo(shaftX, bits.straight ? cy - s * 0.18 : cy - s * 0.06);
    ctx.stroke();
    if (bits.straight) {
      ctx.beginPath();
      ctx.moveTo(shaftX, cy - s * 0.36);
      ctx.lineTo(shaftX - s * 0.14, cy - s * 0.15);
      ctx.lineTo(shaftX + s * 0.14, cy - s * 0.15);
      ctx.closePath();
      ctx.fill();
    }
    if (bits.left) {
      const by = bits.straight ? cy - s * 0.01 : cy - s * 0.06;
      ctx.beginPath();
      ctx.moveTo(shaftX, by);
      ctx.lineTo(shaftX - s * 0.17, by);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(shaftX - s * 0.32, by);
      ctx.lineTo(shaftX - s * 0.14, by - s * 0.12);
      ctx.lineTo(shaftX - s * 0.14, by + s * 0.12);
      ctx.closePath();
      ctx.fill();
    }
    if (bits.right) {
      const by = bits.straight ? cy - s * 0.01 : cy - s * 0.06;
      ctx.beginPath();
      ctx.moveTo(shaftX, by);
      ctx.lineTo(shaftX + s * 0.17, by);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(shaftX + s * 0.32, by);
      ctx.lineTo(shaftX + s * 0.14, by - s * 0.12);
      ctx.lineTo(shaftX + s * 0.14, by + s * 0.12);
      ctx.closePath();
      ctx.fill();
    }
    ctx.restore();
  }

  function drawOverlay(model, w, h, wideMode) {
    const u = wideMode
      ? clamp(Math.min(w / 1920, h / 480), 0.48, 1.5)
      : clamp(Math.min(w / 1400, h / 820), 0.65, 1.45);
    const padX = Math.round(26 * u);
    const railW = Math.round(356 * u);
    const rightRailX = padX + railW;
    const ko = model.lang === "ko";

    // === 1. LEFT FLOATING TESLA DRIVING RAIL ===
    {
      // 1a. PRND Gear Strip
      const gears = ["P", "R", "N", "D"];
      const gearY = Math.round(34 * u);
      for (let i = 0; i < gears.length; i += 1) {
        const g = gears[i];
        const gx = padX + 12 * u + i * 34 * u;
        const active = model.gear === g;
        ctx.font = `${active ? 700 : 500} ${Math.round((active ? 26 : 22) * u)}px ${FONT_NUM}`;
        ctx.fillStyle = active ? WHITE : DIM;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(g, gx, gearY);
        if (active) {
          roundRectPath(ctx, gx - 9 * u, gearY + 16 * u, 18 * u, 3 * u, 1.5 * u);
          ctx.fillStyle = TESLA_BLUE;
          ctx.fill();
        }
      }

      // 1b. Clean Tesla LIMIT Plate (top-right of left rail)
      if (model.roadLimitKph !== null && model.roadLimitKph > 0) {
        const limDisp = Math.round(model.isMetric ? model.roadLimitKph : model.roadLimitKph * KPH_TO_MPH);
        const limTxt = String(limDisp);
        const pw = 72 * u;
        const ph = 66 * u;
        const px = rightRailX - pw;
        const py = 16 * u;
        const over = (anim.speed > limDisp + 4);
        roundRectPath(ctx, px, py, pw, ph, 10 * u);
        ctx.fillStyle = "#f4f7fc";
        ctx.fill();
        ctx.strokeStyle = over ? CORAL : "#c6ceda";
        ctx.lineWidth = (over ? 3 : 2) * u;
        ctx.stroke();
        ctx.font = `700 ${Math.round(11 * u)}px ${FONT_NUM}`;
        ctx.fillStyle = "#4c5462";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText("LIMIT", px + pw * 0.5, py + 15 * u);
        ctx.font = `800 ${Math.round((limTxt.length >= 3 ? 30 : 36) * u)}px ${FONT_NUM}`;
        ctx.fillStyle = "#0e121a";
        ctx.fillText(limTxt, px + pw * 0.5, py + 44 * u);
      }

      // 1c. Hero Speed Numeral + Unit
      const topShift = wideMode ? 0 : Math.round(20 * u);
      const speedY = Math.round(146 * u) + topShift;
      ctx.font = `300 ${Math.round(132 * u)}px ${FONT_NUM}`;
      ctx.fillStyle = WHITE;
      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillText(String(Math.max(0, Math.round(anim.speed))), padX + 4 * u, speedY);
      ctx.font = `500 ${Math.round(20 * u)}px ${FONT_NUM}`;
      ctx.fillStyle = MUTED;
      ctx.fillText(model.isMetric ? "km/h" : "mph", padX + 10 * u, speedY + 72 * u);

      // 1d. Tesla Blue Autosteer Wheel + MAX Cruise Capsule
      const wcx = rightRailX - 36 * u;
      const wcy = Math.round(126 * u) + topShift;
      const wr = 25 * u;
      ctx.save();
      if (model.latActive) {
        ctx.shadowColor = "rgba(56,142,255,0.55)";
        ctx.shadowBlur = 16 * u;
        ctx.fillStyle = TESLA_BLUE;
      } else {
        ctx.fillStyle = "#1c222e";
      }
      ctx.beginPath();
      ctx.arc(wcx, wcy, wr, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();

      ctx.save();
      ctx.translate(wcx, wcy);
      ctx.rotate((-anim.steer * Math.PI) / 180);
      const wFg = model.latActive ? WHITE : MUTED;
      ctx.strokeStyle = wFg;
      ctx.fillStyle = wFg;
      ctx.lineWidth = 3.2 * u;
      ctx.beginPath();
      ctx.arc(0, 0, wr * 0.62, 0, Math.PI * 2);
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(0, 0, 3.6 * u, 0, Math.PI * 2);
      ctx.fill();
      for (const deg of [0, 180, 90]) {
        const rad = (deg * Math.PI) / 180;
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(Math.cos(rad) * (wr * 0.58), Math.sin(rad) * (wr * 0.58));
        ctx.stroke();
      }
      ctx.restore();

      // MAX Cruise Capsule
      const capW = 88 * u;
      const capH = 56 * u;
      const capX = rightRailX - capW;
      const capY = Math.round(170 * u) + topShift;
      roundRectPath(ctx, capX, capY, capW, capH, 12 * u);
      ctx.fillStyle = GLASS_BG;
      ctx.fill();
      ctx.strokeStyle = model.engaged ? TESLA_BLUE : GLASS_BORDER;
      ctx.lineWidth = (model.engaged ? 2 : 1.2) * u;
      ctx.stroke();
      ctx.font = `700 ${Math.round(12 * u)}px ${FONT_NUM}`;
      ctx.fillStyle = model.engaged ? TESLA_CYAN : DIM;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText("MAX", capX + capW * 0.5, capY + 14 * u);
      ctx.font = `700 ${Math.round(28 * u)}px ${FONT_NUM}`;
      ctx.fillStyle = model.engaged ? WHITE : MUTED;
      ctx.fillText(model.cruiseDisp !== null ? String(Math.round(model.cruiseDisp)) : "--", capX + capW * 0.5, capY + 39 * u);

      // 1e. Authentic Tesla Bidirectional EV Power / Regen Bar
      const prY = Math.round(252 * u) + topShift;
      const prH = 7 * u;
      const midX = padX + railW * 0.5;
      roundRectPath(ctx, padX, prY, railW, prH, 3.5 * u);
      ctx.fillStyle = "#1c222e";
      ctx.fill();
      const accelVal = model.braking ? Math.min(-0.8, anim.accel) : anim.accel;
      const prFrac = clamp(accelVal / 3.0, -1, 1);
      if (prFrac > 0.02) {
        const bw = Math.max(6 * u, railW * 0.5 * prFrac);
        roundRectPath(ctx, midX, prY, bw, prH, 3.5 * u);
        ctx.fillStyle = TESLA_CYAN;
        ctx.fill();
      } else if (prFrac < -0.02) {
        const bw = Math.max(6 * u, railW * 0.5 * (-prFrac));
        roundRectPath(ctx, midX - bw, prY, bw, prH, 3.5 * u);
        ctx.fillStyle = REGEN_GREEN;
        ctx.fill();
      }
      roundRectPath(ctx, midX - 1.5 * u, prY - 3 * u, 3 * u, prH + 6 * u, 1.5 * u);
      ctx.fillStyle = "#bcc6d6";
      ctx.fill();
      ctx.font = `600 ${Math.round(13 * u)}px ${FONT_SANS}`;
      ctx.fillStyle = DIM;
      ctx.textAlign = "left";
      ctx.fillText(ko ? "회생" : "REGEN", padX, prY + 20 * u);
      ctx.textAlign = "right";
      ctx.fillText(ko ? "출력" : "POWER", rightRailX, prY + 20 * u);

      // 1f. WorldView-NOO Status + Gap Card
      const cardY = Math.round(296 * u) + topShift;
      const cardH = 92 * u;
      const accent = model.wvActive
        ? (model.wvIntent === 1 || model.wvIntent === 2 ? TESLA_CYAN : (model.wvIntent === 5 ? AMBER : TESLA_BLUE))
        : (model.engaged ? TESLA_BLUE : DIM);
      roundRectPath(ctx, padX, cardY, railW, cardH, 14 * u);
      ctx.fillStyle = GLASS_BG;
      ctx.fill();
      ctx.strokeStyle = model.wvActive ? accent : GLASS_BORDER;
      ctx.lineWidth = 1.2 * u;
      ctx.stroke();

      ctx.fillStyle = accent;
      ctx.beginPath();
      ctx.arc(padX + 20 * u, cardY + 26 * u, 5.5 * u, 0, Math.PI * 2);
      ctx.fill();

      const intentLabels = ko
        ? ["월드뷰 FSD", "좌측 차로변경", "우측 차로변경", "교차로 좌회전", "교차로 우회전", "신호 · 정지 제어"]
        : ["WorldView FSD", "Lane Change L", "Lane Change R", "Left Turn", "Right Turn", "Stop Control"];
      const modeLbl = model.wvActive
        ? (intentLabels[model.wvIntent] || intentLabels[0])
        : (model.engaged ? (ko ? "오토파일럿" : "Autopilot") : (ko ? "주행 대기" : "Standby"));
      ctx.font = `600 ${Math.round(22 * u)}px ${FONT_SANS}`;
      ctx.fillStyle = WHITE;
      ctx.textAlign = "left";
      ctx.fillText(modeLbl, padX + 36 * u, cardY + 26 * u);

      if (model.wvConnected) {
        const alignTxt = model.wvAlign === 0 ? "MAP" : (model.wvAlign === 1 ? "COARSE" : "VISION");
        roundRectPath(ctx, rightRailX - 82 * u, cardY + 13 * u, 68 * u, 26 * u, 6 * u);
        ctx.fillStyle = GLASS_INNER;
        ctx.fill();
        ctx.font = `700 ${Math.round(13 * u)}px ${FONT_NUM}`;
        ctx.fillStyle = TESLA_CYAN;
        ctx.textAlign = "center";
        ctx.fillText(alignTxt, rightRailX - 48 * u, cardY + 26 * u);
      }

      // Row 2: Gap ticks + Lead distance
      ctx.font = `600 ${Math.round(15 * u)}px ${FONT_SANS}`;
      ctx.fillStyle = MUTED;
      ctx.textAlign = "left";
      ctx.fillText(ko ? "차간" : "GAP", padX + 18 * u, cardY + 66 * u);
      for (let i = 0; i < 4; i += 1) {
        const gx = padX + 62 * u + i * 28 * u;
        roundRectPath(ctx, gx, cardY + 60 * u, 22 * u, 10 * u, 4 * u);
        ctx.fillStyle = (i + 1) <= model.gap ? TESLA_BLUE : "#242c3a";
        ctx.fill();
      }
      const lead = model.vehicles.find((v) => v.primary);
      if (lead) {
        const dp = formatDistanceParts(lead.x, model.isMetric);
        ctx.font = `600 ${Math.round(18 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = SILVER;
        ctx.textAlign = "right";
        ctx.fillText(ko ? `선행 ${dp.num}${dp.unit}` : `Lead ${dp.num}${dp.unit}`, rightRailX - 16 * u, cardY + 66 * u);
      }

      // 1g. Bottom-Left: Authentic Tesla Horizontal EV Battery Capsule + Signal Note
      const botY = wideMode ? Math.round(436 * u) : Math.round(h - 36 * u);
      if (model.batteryPct !== null) {
        const pct = Math.round(clamp(model.batteryPct, 0, 100));
        const bw = 44 * u;
        const bh = 22 * u;
        roundRectPath(ctx, padX, botY - bh * 0.5, bw, bh, 5 * u);
        ctx.fillStyle = "#12161e";
        ctx.fill();
        ctx.strokeStyle = "#949eae";
        ctx.lineWidth = 1.6 * u;
        ctx.stroke();
        roundRectPath(ctx, padX + bw + 1 * u, botY - 5 * u, 4 * u, 10 * u, 1.5 * u);
        ctx.fillStyle = "#949eae";
        ctx.fill();
        const fw = Math.max(4 * u, (bw - 6 * u) * clamp(pct / 100, 0.06, 1));
        roundRectPath(ctx, padX + 3 * u, botY - bh * 0.5 + 3 * u, fw, bh - 6 * u, 3 * u);
        ctx.fillStyle = pct < 20 ? AMBER : REGEN_GREEN;
        ctx.fill();
        ctx.font = `600 ${Math.round(23 * u)}px ${FONT_NUM}`;
        ctx.fillStyle = WHITE;
        ctx.textAlign = "left";
        ctx.fillText(`${pct}%`, padX + bw + 14 * u, botY);
      }

      let sigTxt = "";
      let sigCol = MUTED;
      if (model.light.red) { sigTxt = ko ? "적신호 정지" : "Red Signal"; sigCol = CORAL; }
      else if (model.light.yellow) { sigTxt = ko ? "황신호 주의" : "Yellow"; sigCol = AMBER; }
      else if (model.light.leftArrow) { sigTxt = ko ? "직진 · 좌회전" : "Green + Left"; sigCol = REGEN_GREEN; }
      else if (model.light.green) { sigTxt = ko ? "녹신호 진행" : "Green Signal"; sigCol = REGEN_GREEN; }
      if (sigTxt) {
        ctx.font = `600 ${Math.round(18 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = sigCol;
        ctx.textAlign = "right";
        ctx.fillText(sigTxt, rightRailX, botY);
      }
    }

    // === 2. TOP-CENTER DYNAMIC ALERT PILL (Only on Active Maneuver or Speed Camera) ===
    {
      let alertTxt = null;
      let accent = TESLA_BLUE;
      if (model.wvActive && model.wvIntent > 0) {
        const msgs = ko
          ? ["", "좌측 차로변경 진행", "우측 차로변경 진행", "교차로 좌회전 진행", "교차로 우회전 진행", "정지선 감속 · 양보"]
          : ["", "Changing Lane Left", "Changing Lane Right", "Turning Left", "Turning Right", "Stopping for Control"];
        alertTxt = msgs[model.wvIntent] || null;
        accent = model.wvIntent >= 5 ? AMBER : TESLA_BLUE;
      } else if (model.sdiDistM !== null && model.sdiDistM > 0) {
        const dp = formatDistanceParts(model.sdiDistM, model.isMetric);
        const limStr = model.roadLimitKph ? ` ${Math.round(model.isMetric ? model.roadLimitKph : model.roadLimitKph * KPH_TO_MPH)}` : "";
        alertTxt = `${model.sdiLabel}${limStr}  ·  ${dp.num}${dp.unit}`;
        accent = CORAL;
      }
      if (alertTxt) {
        ctx.font = `600 ${Math.round(20 * u)}px ${FONT_SANS}`;
        const tw = ctx.measureText(alertTxt).width;
        const pw = clamp(tw + 60 * u, 240 * u, 500 * u);
        const ph = 42 * u;
        const px = (wideMode ? w * 0.485 : w * 0.49) - pw * 0.5;
        const py = 14 * u;
        roundRectPath(ctx, px, py, pw, ph, ph * 0.5);
        ctx.fillStyle = GLASS_BG;
        ctx.fill();
        ctx.strokeStyle = accent;
        ctx.lineWidth = 1.4 * u;
        ctx.stroke();
        ctx.fillStyle = accent;
        ctx.beginPath();
        ctx.arc(px + 22 * u, py + ph * 0.5, 5.5 * u, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillStyle = WHITE;
        ctx.textAlign = "left";
        ctx.textBaseline = "middle";
        ctx.fillText(alertTxt, px + 36 * u, py + ph * 0.5);
      }
    }

    // === 3. TOP-RIGHT MINIMAL STATUS BAR (Temp · Clock) ===
    {
      const cy = 32 * u;
      let rx = w - padX;
      const clockStr = model.clockOverride || formatClockHM(new Date());
      ctx.font = `600 ${Math.round(25 * u)}px ${FONT_NUM}`;
      ctx.fillStyle = WHITE;
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      ctx.fillText(clockStr, rx, cy);
      rx -= ctx.measureText(clockStr).width + 16 * u;

      if (model.tempC !== null) {
        ctx.fillStyle = DIM;
        ctx.beginPath();
        ctx.arc(rx + 4 * u, cy, 2.5 * u, 0, Math.PI * 2);
        ctx.fill();
        rx -= 12 * u;
        ctx.fillStyle = SILVER;
        ctx.fillText(`${Math.round(model.tempC)}°`, rx, cy);
      }
    }

    // === 4. UNIFIED TESLA DARK-GLASS NAVIGATION CARD (Right Side) ===
    {
      const cardW = Math.round(404 * u);
      const cardX = w - padX - cardW;
      const cardY = Math.round(62 * u);
      const hasNav = Boolean(model.tbt || model.lanesBar || model.eta);

      if (!hasNav) {
        const cardH = Math.round(146 * u);
        roundRectPath(ctx, cardX, cardY, cardW, cardH, 18 * u);
        ctx.fillStyle = GLASS_BG;
        ctx.fill();
        ctx.strokeStyle = GLASS_BORDER;
        ctx.lineWidth = 1.2 * u;
        ctx.stroke();
        ctx.textAlign = "left";
        ctx.textBaseline = "middle";
        ctx.font = `600 ${Math.round(19 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = MUTED;
        ctx.fillText(ko ? "월드뷰 주행 정보" : "WorldView Telemetry", cardX + 22 * u, cardY + 32 * u);
        ctx.font = `600 ${Math.round(23 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = WHITE;
        ctx.fillText(ko ? `인식 객체 ${model.vehicles.length}대` : `${model.vehicles.length} Tracked Objects`, cardX + 22 * u, cardY + 78 * u);
        ctx.font = `500 ${Math.round(18 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = TESLA_CYAN;
        ctx.fillText(ko ? "경로 안내 대기 중" : "No Active Route", cardX + 22 * u, cardY + 114 * u);
        return;
      }

      const cardH = Math.round(396 * u);
      roundRectPath(ctx, cardX, cardY, cardW, cardH, 18 * u);
      ctx.fillStyle = GLASS_BG;
      ctx.fill();
      ctx.strokeStyle = GLASS_BORDER;
      ctx.lineWidth = 1.2 * u;
      ctx.stroke();

      // Section 1: Primary TBT
      if (model.tbt) {
        drawTurnArrowVector(model.tbt.turnType, cardX + 54 * u, cardY + 68 * u, 54 * u, WHITE);
        const dp = formatDistanceParts(model.tbt.distanceM, model.isMetric);
        ctx.font = `700 ${Math.round(52 * u)}px ${FONT_NUM}`;
        ctx.fillStyle = WHITE;
        ctx.textAlign = "left";
        ctx.textBaseline = "middle";
        ctx.fillText(dp.num, cardX + 108 * u, cardY + 54 * u);
        const dw = ctx.measureText(dp.num).width;
        ctx.font = `600 ${Math.round(25 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = MUTED;
        ctx.fillText(dp.unit, cardX + 108 * u + dw + 5 * u, cardY + 64 * u);
        if (model.tbt.text) {
          ctx.font = `600 ${Math.round(22 * u)}px ${FONT_SANS}`;
          ctx.fillStyle = SILVER;
          ctx.fillText(model.tbt.text, cardX + 108 * u, cardY + 102 * u, cardW - 126 * u);
        }
      }

      // Hairline divider
      ctx.strokeStyle = "rgba(62,74,96,0.55)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(cardX + 20 * u, cardY + 142 * u);
      ctx.lineTo(cardX + cardW - 20 * u, cardY + 142 * u);
      ctx.stroke();

      // Section 2: Integrated Lane Guidance inside Nav Card
      if (model.lanesBar?.items?.length) {
        const items = model.lanesBar.items;
        const cellW = Math.min(58 * u, (cardW - 48 * u) / items.length);
        const cellH = 56 * u;
        const totalW = items.length * cellW;
        const lx0 = cardX + (cardW - totalW) * 0.5;
        const ly0 = cardY + 158 * u;
        for (let i = 0; i < items.length; i += 1) {
          const it = items[i];
          const x = lx0 + i * cellW;
          if (it.recommended) {
            roundRectPath(ctx, x + 3 * u, ly0, cellW - 6 * u, cellH, 9 * u);
            ctx.fillStyle = GLASS_INNER;
            ctx.fill();
            ctx.strokeStyle = TESLA_BLUE;
            ctx.lineWidth = 1.4 * u;
            ctx.stroke();
          }
          drawLaneArrow(x + cellW * 0.5, ly0 + cellH * 0.5, cellW * 0.92, it.turnCode, it.recommended ? WHITE : DIM);
          if (i === model.lanesBar.currentIndex) {
            roundRectPath(ctx, x + 12 * u, ly0 + cellH + 6 * u, cellW - 24 * u, 3.5 * u, 2 * u);
            ctx.fillStyle = TESLA_CYAN;
            ctx.fill();
          }
        }
      }

      // Section 3: Next Turn Sub-Strip
      const nextY = cardY + 248 * u;
      roundRectPath(ctx, cardX + 16 * u, nextY, cardW - 32 * u, 52 * u, 11 * u);
      ctx.fillStyle = GLASS_INNER;
      ctx.fill();
      ctx.textBaseline = "middle";
      if (model.tbt?.next) {
        ctx.font = `600 ${Math.round(17 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = MUTED;
        ctx.textAlign = "left";
        ctx.fillText(ko ? "다음" : "THEN", cardX + 32 * u, nextY + 26 * u);
        drawTurnArrowVector(model.tbt.next.turnType, cardX + 106 * u, nextY + 26 * u, 26 * u, WHITE);
        const np = formatDistanceParts(model.tbt.next.distanceM, model.isMetric);
        ctx.font = `600 ${Math.round(22 * u)}px ${FONT_NUM}`;
        ctx.fillStyle = WHITE;
        ctx.fillText(`${np.num}${np.unit}`, cardX + 136 * u, nextY + 26 * u);
      } else {
        ctx.font = `500 ${Math.round(18 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = MUTED;
        ctx.textAlign = "left";
        ctx.fillText(ko ? "경로 안내 중" : "Following Route", cardX + 32 * u, nextY + 26 * u);
      }

      // Section 4: Integrated Trip ETA Footer
      if (model.eta) {
        const now = new Date();
        const arrival = new Date(now.getTime() + model.eta.remainingTimeSec * 1000);
        const etaStr = model.clockOverride ? "8:18" : formatClockHM(arrival);
        const mins = Math.max(1, Math.round(model.eta.remainingTimeSec / 60));
        const dur = mins >= 60
          ? (ko ? `${Math.floor(mins / 60)}시간 ${mins % 60}분` : `${Math.floor(mins / 60)}h ${mins % 60}m`)
          : (ko ? `${mins}분` : `${mins} min`);
        const dist = formatDistanceParts(model.eta.remainingDistanceM, model.isMetric);

        ctx.font = `700 ${Math.round(26 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = WHITE;
        ctx.textAlign = "left";
        ctx.fillText(dur, cardX + 22 * u, cardY + 340 * u);

        ctx.font = `600 ${Math.round(24 * u)}px ${FONT_NUM}`;
        ctx.fillStyle = SILVER;
        ctx.textAlign = "right";
        ctx.fillText(`${dist.num} ${dist.unit}`, cardX + cardW - 22 * u, cardY + 340 * u);

        ctx.font = `500 ${Math.round(17 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = MUTED;
        ctx.textAlign = "left";
        ctx.fillText(ko ? `${etaStr} 도착 예정` : `Arrival ${etaStr}`, cardX + 22 * u, cardY + 372 * u);
      }
    }
  }

  function render(model, nowMs = Number(target.performance?.now?.() ?? Date.now())) {
    const dpr = clamp(Number(target.devicePixelRatio) || 1, 1, 2.5);
    const cssW = Math.max(320, Math.round(canvas.clientWidth || canvas.width / dpr || 1280));
    const cssH = Math.max(180, Math.round(canvas.clientHeight || canvas.height / dpr || 480));
    const bufW = Math.round(cssW * dpr);
    const bufH = Math.round(cssH * dpr);
    if (canvas.width !== bufW || canvas.height !== bufH) {
      canvas.width = bufW;
      canvas.height = bufH;
    }

    const dt = anim.lastTimeMs > 0 ? clamp((nowMs - anim.lastTimeMs) / 1000, 0.001, 0.12) : 0.033;
    anim.lastTimeMs = nowMs;
    const smooth = 1 - Math.exp(-dt * 12);
    anim.speed = lerp(anim.speed, model.speedDisp || 0, smooth);
    anim.steer = lerp(anim.steer, model.steeringDeg || 0, smooth);
    anim.curv = lerp(anim.curv, model.curvature || 0, smooth);
    anim.accel = lerp(anim.accel, model.accelMps2 || 0, smooth);

    ctx.save();
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = STUDIO_BG;
    ctx.fillRect(0, 0, cssW, cssH);

    const wideMode = cssW / Math.max(1, cssH) >= 2.05;
    drawRoadScene(model, cssW, cssH, wideMode, nowMs * 0.001);
    drawOverlay(model, cssW, cssH, wideMode);
    ctx.restore();
    return true;
  }

  return Object.freeze({ render });
}
