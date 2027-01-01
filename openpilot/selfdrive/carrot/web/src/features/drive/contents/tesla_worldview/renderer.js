/* Tesla FSD-inspired WorldView HUD renderer for Carrot Web (tablet & wide split).
 * Pure HTML5 2D perspective canvas — zero external asset dependencies, crisp Retina DPR,
 * adapts seamlessly between ultra-wide (3.8:1 cluster strip) and tablet landscape (16:10).
 */

const OBSIDIAN = "#050608";
const WHITE = "#f4f7fc";
const MUTED = "#949caa";
const DIM = "#5e6674";
const GREEN = "#32d76a";
const BLUE = "#1c7cff";
const SKY = "#4ea8ff";
const AMBER = "#f5a826";
const CRIMSON = "#e42448";
const RED_LIGHT = "#f53a36";
const YELLOW_LIGHT = "#fac424";
const YELLOW_LINE = "#e8ad2a";
const FONT_SANS = '"Pretendard", "Noto Sans KR", -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif';
const FONT_NUM = '"Pretendard", "Inter", "SF Pro Display", -apple-system, system-ui, sans-serif';

const MPS_TO_KPH = 3.6;
const MPS_TO_MPH = 2.2369362920544;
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
    case 12:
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
    case 8:
    case 14:
      return { left: true, straight: false, right: false };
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
  const h = date.getHours();
  const m = String(date.getMinutes()).padStart(2, "0");
  return `${h}:${m}`;
}

function resolveSdiLabel(naviSpeed, carrotMan, lang) {
  const ko = lang === "ko";
  if (naviSpeed?.sectionActive) return ko ? "구간단속" : "SECTION CAM";
  const t = num(naviSpeed?.sdiType, null);
  if (t !== null && naviSpeed?.sdiPresent) {
    if (t === 0) return ko ? "과속단속" : "SPEED CAM";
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

function resolveSpeedBadge(naviSpeed, carrotMan, lang) {
  const ko = lang === "ko";
  if (naviSpeed?.sectionActive) return { text: ko ? "구간단속" : "SECTION", bg: AMBER };
  if (naviSpeed?.sdiPresent) {
    const t = num(naviSpeed?.sdiType, 0);
    if (t === 2 || t === 3) return { text: ko ? "구간" : "AVG", bg: AMBER };
    if (t === 7 || t === 8 || t === 22) return { text: ko ? "어린이" : "SCHOOL", bg: "#f27230" };
    return { text: ko ? "카메라" : "CAM", bg: AMBER };
  }
  if ((num(carrotMan?.xSpdDist, 0) || 0) > 0) {
    return { text: ko ? "카메라" : "CAM", bg: AMBER };
  }
  return null;
}

/**
 * Extracts a clean, flat view model from CarrotDriveLiveStateProvider's snapshot
 * (plus optional demo fallback when previewing offline).
 */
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

  // Gap bars 1..4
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

  // Speed limit + SDI camera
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

  // Traffic light priority: nooAux -> carrotNavi.signal -> longitudinalPlan.trafficState -> carrotMan
  let light = { red: false, yellow: false, green: false, leftArrow: false };
  const nooL = num(nooAux?.lightState, 0);
  const sig = navi.signal || null;
  const ts = num(lp.trafficState, num(cm.trafficState, 0));
  if (nooL > 0) {
    light = {
      red: nooL === 1,
      yellow: nooL === 3,
      green: nooL === 2,
      leftArrow: Boolean(nooAux?.leftArrow),
    };
  } else if (sig?.visible && (sig.redOn || sig.greenOn || sig.leftOn)) {
    light = {
      red: Boolean(sig.redOn),
      yellow: false,
      green: Boolean(sig.greenOn),
      leftArrow: Boolean(sig.leftOn),
    };
  } else if (ts === 1) {
    light.red = true;
  } else if (ts === 2) {
    light.green = true;
  } else if (ts === 3) {
    light.yellow = true;
  }

  // Lane guidance
  const naviLane = navi.lane || null;
  let lanesBar = null;
  if (naviLane?.present && Array.isArray(naviLane.available) && naviLane.available.length > 0) {
    const count = clamp(num(naviLane.count, naviLane.available.length), 1, 7);
    const items = [];
    for (let i = 0; i < count; i += 1) {
      const code = num(naviLane.available[i], 0);
      items.push({
        recommended: code > 0,
        turnCode: code > 0 ? code : 2,
      });
    }
    lanesBar = {
      count,
      currentIndex: Math.floor(count / 2),
      items,
    };
  }

  // TBT guidance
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

  // Route ETA
  const route = navi.route || null;
  let eta = null;
  if (route?.present && (num(route.remainingDistanceM, 0) > 0 || num(route.remainingTimeSec, 0) > 0)) {
    eta = {
      remainingDistanceM: Math.max(0, num(route.remainingDistanceM, 0)),
      remainingTimeSec: Math.max(0, num(route.remainingTimeSec, 0)),
    };
  }

  // Path & curvature
  const posX = Array.isArray(model?.position?.x) ? model.position.x : null;
  const posY = Array.isArray(model?.position?.y) ? model.position.y : null;
  const curvature = clamp(
    num(ctrl.desiredCurvature, num(ctrl.curvature, -(steeringDeg * 0.00025))),
    -0.035,
    0.035,
  );

  // Stop line & crosswalk distance
  const stopLineM = num(nooAux?.stopLineM, null)
    ?? ((num(lp.xStop, 0) > 2.5 && num(lp.xStop, 0) < 65) ? num(lp.xStop) : null);
  const crosswalkM = num(nooAux?.crosswalkM, null)
    ?? (stopLineM !== null ? stopLineM + 2.4 : null);

  // Lane markings from modelV2.laneLines + carState line types
  const laneLines = [];
  if (Array.isArray(model.laneLines) && Array.isArray(model.laneLineProbs)) {
    for (let i = 0; i < model.laneLines.length; i += 1) {
      const prob = num(model.laneLineProbs[i], 0);
      const line = model.laneLines[i];
      if (prob < 0.25 || !Array.isArray(line?.x) || !Array.isArray(line?.y)) continue;
      laneLines.push({ index: i, prob, x: line.x, y: line.y });
    }
  }

  // Surrounding vehicles: deduplicated from radarState + modelV2.leadsV3 + liveTracks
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
      // modelV2 y is right-positive in openpilot v2 / left-positive in some schemas — radar overrides near leads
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
    if (dx !== null && dx > 4.0 && dx < 72.0) {
      pushVehicle(dx, dy, "car", false, null);
    }
  }

  // WorldView intent & status
  const wvActive = Boolean(wvState?.active || wvPlan?.active);
  const wvConnected = Boolean(wvState?.connected || wvActive);
  const wvIntent = num(wvPlan?.intent, 0);
  const wvAlign = num(wvState?.alignState, 2);

  // Battery SOC / Temp
  const batteryPct = num(car.fuelGauge, null);
  const cpuTemps = Array.isArray(dev.cpuTempC) ? dev.cpuTempC : [];
  const tempC = cpuTemps.length ? num(cpuTemps[0], null) : null;

  return {
    hasLiveData,
    isMetric,
    lang,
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
    leftLaneLineType: num(car.leftLaneLine, 0),
    rightLaneLineType: num(car.rightLaneLine, 0),
    roadLimitKph,
    sdiDistM,
    sdiLabel: resolveSdiLabel(naviSpeed, cm, lang),
    speedBadge: resolveSpeedBadge(naviSpeed, cm, lang),
    light,
    lanesBar,
    tbt,
    eta,
    posX,
    posY,
    curvature,
    laneLines,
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
    bottomPct: batteryPct !== null ? batteryPct : (engaged ? 87 : null),
  };
}

/**
 * Rich demo model matching the user's reference concept for standalone visual testing
 * or when previewing without an active car link.
 */
export function createDemoTeslaHudModel(options = {}) {
  return {
    hasLiveData: true,
    isMetric: options.isMetric !== false,
    lang: options.lang || "ko",
    speedDisp: options.speedDisp ?? 0,
    cruiseDisp: options.cruiseDisp ?? 80,
    engaged: true,
    latActive: true,
    braking: (options.speedDisp ?? 0) < 2,
    accelMps2: 0.05,
    steeringDeg: options.steeringDeg ?? -6,
    gap: 3,
    leftBlinker: Boolean(options.leftBlinker),
    rightBlinker: false,
    leftBlindspot: false,
    rightBlindspot: false,
    leftLaneLineType: 3,
    rightLaneLineType: 2,
    roadLimitKph: options.roadLimitKph ?? 60,
    sdiDistM: options.sdiDistM ?? 280,
    sdiLabel: options.sdiLabel ?? "과속단속",
    speedBadge: options.speedBadge ?? { text: "카메라", bg: AMBER },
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
    laneLines: [],
    stopLineM: options.stopLineM !== undefined ? options.stopLineM : 14.5,
    crosswalkM: options.crosswalkM !== undefined ? options.crosswalkM : 16.5,
    vehicles: [
      { x: 26, y: 0.0, kind: "car", primary: true, speedKph: 0 },
      { x: 36, y: -3.4, kind: "truck", primary: false, speedKph: 0 },
      { x: 23, y: 3.1, kind: "motorcycle", primary: false, speedKph: 0 },
      { x: 17.5, y: -4.2, kind: "pedestrian", primary: false, speedKph: 0 },
      { x: 46, y: 3.3, kind: "car", primary: false, speedKph: 10 },
    ],
    fcw: false,
    laneChangeDir: "none",
    wvActive: true,
    wvConnected: true,
    wvIntent: options.wvIntent ?? 0,
    wvAlign: 0,
    batteryPct: options.batteryPct ?? 18,
    tempC: options.tempC ?? 12,
    bottomPct: 87,
    clockOverride: options.clockOverride || null,
  };
}

export function createTeslaWorldViewRenderer({ canvas, target = globalThis } = {}) {
  const ctx = canvas?.getContext?.("2d");
  if (!ctx) return null;

  // Smooth interpolated animation state
  const anim = {
    speed: 0,
    steer: 0,
    curv: 0,
    lastTimeMs: 0,
  };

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
    const cx = w * 0.5;
    const horizonY = wideMode ? h * 0.165 : h * 0.225;
    const roadBottomY = h * 0.96;
    const camY = -7.8;
    const camZ = wideMode ? 4.25 : 4.65;
    const focalY = (roadBottomY - horizonY) * (wideMode ? 2.05 : 2.15);
    const focalX = focalY * (wideMode ? 0.96 : 0.88);

    return {
      cx,
      horizonY,
      project(xRight, yFwd, zUp = 0) {
        const dy = yFwd - camY;
        if (dy <= 0.6) return null;
        const inv = 1 / dy;
        const sx = cx + xRight * focalX * inv;
        const sy = horizonY + (camZ - zUp) * focalY * inv;
        const scale = focalX * inv;
        return { x: sx, y: sy, scale, dy };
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
    const halfRoad = laneW * 2.85;

    // 1. Subtle obsidian asphalt surface fading smoothly into black horizon
    const bands = [
      [-4, 15, "#101319"],
      [15, 32, "#0d1016"],
      [32, 54, "#0a0c11"],
      [54, 82, "#07090d"],
      [82, 120, "#050608"],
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

    // 2. Lane lines (double yellow left median + dashed/solid white lanes)
    const drawRibbon = (yStart, yEnd, steps, halfW, rgb, baseAlpha, dashed, xAt) => {
      const dy = (yEnd - yStart) / steps;
      const scroll = dashed ? ((anim.speed / 3.6) * nowSec * 0.45) % 11.0 : 0;
      for (let i = 0; i < steps; i += 1) {
        const y0 = yStart + dy * i;
        const y1 = y0 + dy;
        if (dashed && (((y0 + scroll) % 11.0) + 11.0) % 11.0 > 4.8) continue;
        const fade = y0 < 36 ? 1 : clamp(1 - (y0 - 36) / Math.max(1, yEnd - 36), 0, 1);
        const a = baseAlpha * fade;
        if (a < 0.03) continue;
        const x0 = xAt(y0);
        const x1 = xAt(y1);
        drawQuad3D(proj, [
          [x0 - halfW, y0, 0.01],
          [x0 + halfW, y0, 0.01],
          [x1 + halfW, y1, 0.01],
          [x1 - halfW, y1, 0.01],
        ], `rgba(${rgb},${a.toFixed(3)})`);
      }
    };

    // Double yellow divider on left of ego lane (matches [Image #1])
    for (const d of [-0.14, 0.14]) {
      drawRibbon(-4, 96, 40, 0.068, "235,178,42", 0.94, false, (y) => evalCenterX(model, y) - 0.5 * laneW + d);
    }
    // Outer left muted curb line
    drawRibbon(-4, 92, 34, 0.06, "132,142,160", 0.48, false, (y) => evalCenterX(model, y) - 1.5 * laneW);
    // Ego right lane line + adjacent lane lines
    drawRibbon(-4, 96, 42, 0.08, "232,238,248", 0.9, model.rightLaneLineType === 2 || true, (y) => evalCenterX(model, y) + 0.5 * laneW);
    drawRibbon(-4, 92, 38, 0.075, "180,190,206", 0.55, true, (y) => evalCenterX(model, y) + 1.5 * laneW);
    drawRibbon(-4, 88, 32, 0.06, "132,142,160", 0.42, false, (y) => evalCenterX(model, y) + 2.5 * laneW);

    // 3. Stop line & zebra crosswalk
    if (model.stopLineM !== null && model.stopLineM >= 3 && model.stopLineM <= 68) {
      const d = model.stopLineM;
      const cx = evalCenterX(model, d);
      drawQuad3D(proj, [
        [cx - laneW * 2.1, d - 0.25, 0.015],
        [cx + laneW * 2.1, d - 0.25, 0.015],
        [cx + laneW * 2.1, d + 0.25, 0.015],
        [cx - laneW * 2.1, d + 0.25, 0.015],
      ], "rgba(244,247,252,0.92)");
    }
    if (model.crosswalkM !== null && model.crosswalkM >= 4 && model.crosswalkM <= 76) {
      const d = model.crosswalkM;
      const cx = evalCenterX(model, d);
      for (let k = -6; k <= 6; k += 1) {
        const sx = cx + k * 1.15;
        drawQuad3D(proj, [
          [sx - 0.30, d, 0.014],
          [sx + 0.30, d, 0.014],
          [sx + 0.30, d + 3.4, 0.014],
          [sx - 0.30, d + 3.4, 0.014],
        ], "rgba(214,222,235,0.82)");
      }
    }

    // 4. 3D Painted Lane Floor Arrows
    if (model.lanesBar?.items?.length) {
      const y = 12.2;
      const egoIdx = model.lanesBar.currentIndex;
      for (let i = 0; i < model.lanesBar.items.length; i += 1) {
        const rel = i - egoIdx;
        if (Math.abs(rel) > 2.2) continue;
        const cx = evalCenterX(model, y) + rel * laneW;
        drawFloorArrow3D(proj, cx, y, model.lanesBar.items[i].turnCode);
      }
    }

    // 5. Glowing Translucent Blue Autopilot Path Carpet
    let maxY = 44.0;
    for (const v of model.vehicles) {
      if (v.primary && v.x > 3.5) maxY = Math.min(maxY, Math.max(8.0, v.x - 2.4));
    }
    if (model.stopLineM !== null && (model.light.red || model.braking) && model.stopLineM > 7) {
      maxY = Math.min(maxY, model.stopLineM + 0.3);
    }
    const yStart = 6.9;
    if (maxY > yStart + 1.0) {
      const carpetRgb = !model.engaged
        ? ["96,120,152", "140,168,204", "195,214,236"]
        : model.fcw
          ? ["220,56,44", "245,88,64", "255,196,172"]
          : ["20,112,248", "46,158,255", "156,222,255"];
      const layers = [
        [1.36, carpetRgb[0], 0.28],
        [1.00, carpetRgb[1], 0.62],
        [0.48, carpetRgb[2], 0.80],
      ];
      const steps = 24;
      const dy = (maxY - yStart) / steps;
      const baseHW = 1.02;
      for (const [scaleW, rgb, alphaMax] of layers) {
        for (let i = 0; i < steps; i += 1) {
          const t0 = i / steps;
          const t1 = (i + 1) / steps;
          const y0 = yStart + dy * i;
          const y1 = y0 + dy;
          const fade = Math.max(0, 1 - t0 * t0);
          const a = alphaMax * fade;
          if (a < 0.02) continue;
          const hw0 = baseHW * scaleW * (1 - 0.16 * t0);
          const hw1 = baseHW * scaleW * (1 - 0.16 * t1);
          const x0 = evalCenterX(model, y0);
          const x1 = evalCenterX(model, y1);
          drawQuad3D(proj, [
            [x0 - hw0, y0, 0.02],
            [x0 + hw0, y0, 0.02],
            [x1 + hw1, y1, 0.02],
            [x1 - hw1, y1, 0.02],
          ], `rgba(${rgb},${a.toFixed(3)})`);
        }
      }
    }

    // 6. Depth-sorted 3D Objects: orange reflective bollards + surrounding vehicles
    const drawQueue = [];
    for (let y = 1.2; y <= 48.0; y += 4.2) {
      drawQueue.push({ y, draw: () => drawBollard3D(proj, evalCenterX(model, y) - 0.5 * laneW, y) });
    }
    for (const v of model.vehicles) {
      drawQueue.push({ y: v.x, draw: () => drawSurroundingAgent3D(proj, model, v) });
    }
    drawQueue.sort((a, b) => b.y - a.y);
    for (const item of drawQueue) item.draw();

    // 7. Studio-Lit Pearl-White Ego EV (Rear 3/4 Heroic View with glowing crimson brake bar)
    drawEgoCar3D(proj, model, nowSec);

    // 8. Smooth Obsidian Horizon & Side Vignettes (pure seamless fade to #050608)
    const topGrad = ctx.createLinearGradient(0, 0, 0, proj.horizonY + h * 0.14);
    topGrad.addColorStop(0, "rgba(5,6,8,1)");
    topGrad.addColorStop(0.55, "rgba(5,6,8,0.88)");
    topGrad.addColorStop(1, "rgba(5,6,8,0)");
    ctx.fillStyle = topGrad;
    ctx.fillRect(0, 0, w, proj.horizonY + h * 0.14);

    const sideW = wideMode ? w * 0.25 : w * 0.22;
    const leftGrad = ctx.createLinearGradient(0, 0, sideW, 0);
    leftGrad.addColorStop(0, "rgba(5,6,8,1)");
    leftGrad.addColorStop(0.76, "rgba(5,6,8,0.92)");
    leftGrad.addColorStop(1, "rgba(5,6,8,0)");
    ctx.fillStyle = leftGrad;
    ctx.fillRect(0, 0, sideW, h);

    const rightGrad = ctx.createLinearGradient(w, 0, w - sideW, 0);
    rightGrad.addColorStop(0, "rgba(5,6,8,1)");
    rightGrad.addColorStop(0.76, "rgba(5,6,8,0.92)");
    rightGrad.addColorStop(1, "rgba(5,6,8,0)");
    ctx.fillStyle = rightGrad;
    ctx.fillRect(w - sideW, 0, sideW, h);
  }

  function drawFloorArrow3D(proj, cx, y, code) {
    const bits = decodeLaneTurnBits(code);
    const col = "rgba(218,226,238,0.78)";
    drawQuad3D(proj, [
      [cx - 0.14, y - 1.5, 0.018],
      [cx + 0.14, y - 1.5, 0.018],
      [cx + 0.14, y + 1.25, 0.018],
      [cx - 0.14, y + 1.25, 0.018],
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
    if (bits.straight) {
      tri([cx, y + 2.75], [cx - 0.56, y + 1.2], [cx + 0.56, y + 1.2]);
    }
    if (bits.left) {
      drawQuad3D(proj, [
        [cx - 0.82, y + 0.55, 0.018],
        [cx + 0.10, y + 0.55, 0.018],
        [cx + 0.10, y + 1.05, 0.018],
        [cx - 0.82, y + 1.05, 0.018],
      ], col);
      tri([cx - 1.38, y + 0.80], [cx - 0.62, y + 1.62], [cx - 0.62, y - 0.02]);
    }
    if (bits.right) {
      drawQuad3D(proj, [
        [cx - 0.10, y + 0.55, 0.018],
        [cx + 0.82, y + 0.55, 0.018],
        [cx + 0.82, y + 1.05, 0.018],
        [cx - 0.10, y + 1.05, 0.018],
      ], col);
      tri([cx + 1.38, y + 0.80], [cx + 0.62, y - 0.02], [cx + 0.62, y + 1.62]);
    }
  }

  function drawBollard3D(proj, x, y) {
    const base = proj.project(x, y, 0.0);
    const top = proj.project(x, y, 0.86);
    if (!base || !top) return;
    const hPx = Math.max(2, base.y - top.y);
    const wPx = Math.max(2, base.scale * 0.15);
    const fade = clamp(1 - Math.max(0, y - 16) / 36, 0.25, 1);
    ctx.save();
    ctx.globalAlpha = fade;
    // Orange body
    ctx.fillStyle = "#eb681e";
    roundRectPath(ctx, top.x - wPx * 0.5, top.y, wPx, hPx, wPx * 0.28);
    ctx.fill();
    // White reflective bands
    ctx.fillStyle = "#f2f5fa";
    ctx.fillRect(top.x - wPx * 0.5, top.y + hPx * 0.20, wPx, Math.max(1.5, hPx * 0.14));
    ctx.fillRect(top.x - wPx * 0.5, top.y + hPx * 0.48, wPx, Math.max(1.5, hPx * 0.14));
    ctx.restore();
  }

  function drawSurroundingAgent3D(proj, model, v) {
    const base = proj.project(evalCenterX(model, v.x) + v.y, v.x, 0.0);
    if (!base) return;
    const fade = clamp(1 - Math.max(0, v.x - 26) / 60, 0.30, 0.96);
    ctx.save();
    ctx.globalAlpha = fade;
    const s = base.scale;

    if (v.kind === "pedestrian") {
      const h = Math.max(10, s * 1.72);
      const w = Math.max(4, s * 0.50);
      ctx.fillStyle = "rgba(0,0,0,0.45)";
      ctx.beginPath();
      ctx.ellipse(base.x, base.y, w * 0.6, h * 0.08, 0, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = "#a8b2c2";
      // Head
      ctx.beginPath();
      ctx.arc(base.x, base.y - h * 0.88, Math.max(2.2, w * 0.28), 0, Math.PI * 2);
      ctx.fill();
      // Torso & legs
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
      ctx.fillStyle = "#8a94a6";
      roundRectPath(ctx, base.x - w * 0.34, base.y - h * 0.55, w * 0.68, h * 0.52, w * 0.22);
      ctx.fill();
      ctx.fillStyle = "#adb7c8";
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
      grad.addColorStop(0, "#adb6c4");
      grad.addColorStop(0.7, "#768090");
      grad.addColorStop(1, "#383e4a");
      ctx.fillStyle = grad;
      roundRectPath(ctx, base.x - w * 0.5, base.y - h, w, h * 0.92, Math.max(2, w * 0.06));
      ctx.fill();
      // Rear bumper & tail lights
      ctx.fillStyle = "#20242d";
      ctx.fillRect(base.x - w * 0.48, base.y - h * 0.14, w * 0.96, h * 0.12);
      ctx.fillStyle = "#e03638";
      ctx.fillRect(base.x - w * 0.44, base.y - h * 0.12, w * 0.14, Math.max(2, h * 0.05));
      ctx.fillRect(base.x + w * 0.30, base.y - h * 0.12, w * 0.14, Math.max(2, h * 0.05));
      ctx.restore();
      return;
    }

    // Standard studio-shaded 3D sedan/SUV
    const w = Math.max(11, s * 1.96);
    const h = Math.max(8, s * 1.38);
    // Ground shadow
    ctx.fillStyle = "rgba(0,0,0,0.62)";
    ctx.beginPath();
    ctx.ellipse(base.x, base.y + h * 0.03, w * 0.56, h * 0.14, 0, 0, Math.PI * 2);
    ctx.fill();
    // Wheels
    ctx.fillStyle = "#101218";
    ctx.fillRect(base.x - w * 0.46, base.y - h * 0.22, w * 0.16, h * 0.22);
    ctx.fillRect(base.x + w * 0.30, base.y - h * 0.22, w * 0.16, h * 0.22);
    // Lower body
    const bodyGrad = ctx.createLinearGradient(base.x, base.y - h, base.x, base.y);
    bodyGrad.addColorStop(0, v.primary ? "#cfd7e4" : "#9ba5b6");
    bodyGrad.addColorStop(0.55, v.primary ? "#8e98aa" : "#6b7485");
    bodyGrad.addColorStop(1, "#2c313c");
    ctx.fillStyle = bodyGrad;
    roundRectPath(ctx, base.x - w * 0.50, base.y - h * 0.62, w, h * 0.54, Math.max(2, w * 0.12));
    ctx.fill();
    // Cabin trapezoid
    ctx.beginPath();
    ctx.moveTo(base.x - w * 0.40, base.y - h * 0.58);
    ctx.lineTo(base.x - w * 0.30, base.y - h * 0.98);
    ctx.lineTo(base.x + w * 0.30, base.y - h * 0.98);
    ctx.lineTo(base.x + w * 0.40, base.y - h * 0.58);
    ctx.closePath();
    ctx.fill();
    // Rear window
    ctx.fillStyle = "#151922";
    ctx.beginPath();
    ctx.moveTo(base.x - w * 0.33, base.y - h * 0.61);
    ctx.lineTo(base.x - w * 0.26, base.y - h * 0.90);
    ctx.lineTo(base.x + w * 0.26, base.y - h * 0.90);
    ctx.lineTo(base.x + w * 0.33, base.y - h * 0.61);
    ctx.closePath();
    ctx.fill();
    // Tail lights
    ctx.fillStyle = v.primary ? "#ff3b3c" : "#cf3a3a";
    ctx.fillRect(base.x - w * 0.44, base.y - h * 0.46, w * 0.20, Math.max(2, h * 0.08));
    ctx.fillRect(base.x + w * 0.24, base.y - h * 0.46, w * 0.20, Math.max(2, h * 0.08));
    ctx.restore();
  }

  function drawEgoCar3D(proj, model, nowSec) {
    const rear = proj.project(0, 2.75, 0);
    const front = proj.project(0, 6.95, 0);
    if (!rear || !front) return;

    const rw = rear.scale * 2.02;
    const fw = front.scale * 1.84;
    const hPx = rear.scale * 1.44;
    const cx = rear.x;
    const by = rear.y;
    const ty = front.y - front.scale * 0.45;

    ctx.save();
    // Blindspot warning glowing amber arcs next to ego car
    if (model.leftBlindspot) {
      const g = ctx.createRadialGradient(cx - rw * 0.72, by - hPx * 0.3, 4, cx - rw * 0.72, by - hPx * 0.3, rw * 0.55);
      g.addColorStop(0, "rgba(245,152,32,0.55)");
      g.addColorStop(1, "rgba(245,152,32,0)");
      ctx.fillStyle = g;
      ctx.fillRect(cx - rw * 1.4, by - hPx, rw * 1.0, hPx * 1.2);
    }
    if (model.rightBlindspot) {
      const g = ctx.createRadialGradient(cx + rw * 0.72, by - hPx * 0.3, 4, cx + rw * 0.72, by - hPx * 0.3, rw * 0.55);
      g.addColorStop(0, "rgba(245,152,32,0.55)");
      g.addColorStop(1, "rgba(245,152,32,0)");
      ctx.fillStyle = g;
      ctx.fillRect(cx + rw * 0.4, by - hPx, rw * 1.0, hPx * 1.2);
    }

    // Deep soft ground contact shadow
    const shGrad = ctx.createRadialGradient(cx, by + hPx * 0.04, rw * 0.1, cx, by + hPx * 0.04, rw * 0.68);
    shGrad.addColorStop(0, "rgba(0,0,0,0.92)");
    shGrad.addColorStop(0.65, "rgba(0,0,0,0.55)");
    shGrad.addColorStop(1, "rgba(0,0,0,0)");
    ctx.fillStyle = shGrad;
    ctx.beginPath();
    ctx.ellipse(cx, by + hPx * 0.04, rw * 0.66, hPx * 0.22, 0, 0, Math.PI * 2);
    ctx.fill();

    // Rear tires
    ctx.fillStyle = "#101218";
    roundRectPath(ctx, cx - rw * 0.48, by - hPx * 0.24, rw * 0.17, hPx * 0.26, rw * 0.04);
    ctx.fill();
    roundRectPath(ctx, cx + rw * 0.31, by - hPx * 0.24, rw * 0.17, hPx * 0.26, rw * 0.04);
    ctx.fill();

    // Sculpted Snow White Pearl body shell (rear hatch + fenders + roof perspective)
    const bodyGrad = ctx.createLinearGradient(cx, ty, cx, by);
    bodyGrad.addColorStop(0, "#eef2f8");
    bodyGrad.addColorStop(0.32, "#e0e6ef");
    bodyGrad.addColorStop(0.65, "#c5cdd9");
    bodyGrad.addColorStop(0.86, "#8c95a4");
    bodyGrad.addColorStop(1, "#303540");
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
    ctx.fillStyle = "#d4dce6";
    roundRectPath(ctx, cx - fw * 0.54, ty + hPx * 0.18, fw * 0.15, hPx * 0.09, 4);
    ctx.fill();
    roundRectPath(ctx, cx + fw * 0.39, ty + hPx * 0.18, fw * 0.15, hPx * 0.09, 4);
    ctx.fill();

    // Roof glass / glossy studio highlight
    const roofGrad = ctx.createLinearGradient(cx, ty, cx, by - hPx * 0.78);
    roofGrad.addColorStop(0, "#eef3fa");
    roofGrad.addColorStop(1, "#d5dde8");
    ctx.fillStyle = roofGrad;
    ctx.beginPath();
    ctx.moveTo(cx - fw * 0.33, ty + hPx * 0.08);
    ctx.lineTo(cx + fw * 0.33, ty + hPx * 0.08);
    ctx.lineTo(cx + rw * 0.34, by - hPx * 0.80);
    ctx.lineTo(cx - rw * 0.34, by - hPx * 0.80);
    ctx.closePath();
    ctx.fill();

    // Dark panoramic rear windshield
    const winGrad = ctx.createLinearGradient(cx, by - hPx * 0.80, cx, by - hPx * 0.50);
    winGrad.addColorStop(0, "#0e121a");
    winGrad.addColorStop(0.5, "#1b2230");
    winGrad.addColorStop(1, "#0d1118");
    ctx.fillStyle = winGrad;
    ctx.beginPath();
    ctx.moveTo(cx - rw * 0.35, by - hPx * 0.78);
    ctx.lineTo(cx + rw * 0.35, by - hPx * 0.78);
    ctx.lineTo(cx + rw * 0.42, by - hPx * 0.52);
    ctx.lineTo(cx - rw * 0.42, by - hPx * 0.52);
    ctx.closePath();
    ctx.fill();

    // Dark sculpted lower rear diffuser
    ctx.fillStyle = "#1b1f27";
    ctx.beginPath();
    ctx.moveTo(cx - rw * 0.45, by - hPx * 0.22);
    ctx.lineTo(cx + rw * 0.45, by - hPx * 0.22);
    ctx.lineTo(cx + rw * 0.40, by - hPx * 0.09);
    ctx.lineTo(cx - rw * 0.40, by - hPx * 0.09);
    ctx.closePath();
    ctx.fill();

    // Iconic Full-Width Glowing Crimson EV Rear Light Bar (like EV6 / Ioniq 5 in [Image #1])
    const barY = by - hPx * 0.45;
    const barH = Math.max(4, hPx * 0.075);
    ctx.save();
    ctx.shadowColor = model.braking ? "rgba(255,34,42,0.95)" : "rgba(255,40,48,0.65)";
    ctx.shadowBlur = model.braking ? 22 : 11;
    const ledGrad = ctx.createLinearGradient(cx - rw * 0.46, barY, cx + rw * 0.46, barY);
    ledGrad.addColorStop(0, "#ff2228");
    ledGrad.addColorStop(0.5, model.braking ? "#ff5e56" : "#ff363c");
    ledGrad.addColorStop(1, "#ff2228");
    ctx.strokeStyle = ledGrad;
    ctx.lineWidth = barH;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(cx - rw * 0.45, barY + barH * 0.8);
    ctx.quadraticCurveTo(cx - rw * 0.36, barY - barH * 0.3, cx, barY - barH * 0.3);
    ctx.quadraticCurveTo(cx + rw * 0.36, barY - barH * 0.3, cx + rw * 0.45, barY + barH * 0.8);
    ctx.stroke();
    ctx.restore();

    // Animated amber turn signals
    const blinkOn = Math.floor(nowSec * 2.4) % 2 === 0;
    if (model.leftBlinker && blinkOn) {
      ctx.save();
      ctx.shadowColor = "rgba(255,168,20,0.95)";
      ctx.shadowBlur = 14;
      ctx.fillStyle = "#ffac20";
      roundRectPath(ctx, cx - rw * 0.46, barY + barH * 0.9, rw * 0.16, barH * 0.9, 3);
      ctx.fill();
      ctx.restore();
    }
    if (model.rightBlinker && blinkOn) {
      ctx.save();
      ctx.shadowColor = "rgba(255,168,20,0.95)";
      ctx.shadowBlur = 14;
      ctx.fillStyle = "#ffac20";
      roundRectPath(ctx, cx + rw * 0.30, barY + barH * 0.9, rw * 0.16, barH * 0.9, 3);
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
    ctx.lineWidth = Math.max(2.5, s * 0.075);
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.beginPath();
    ctx.moveTo(shaftX, cy + s * 0.30);
    ctx.lineTo(shaftX, bits.straight ? cy - s * 0.18 : cy - s * 0.06);
    ctx.stroke();
    if (bits.straight) {
      ctx.beginPath();
      ctx.moveTo(shaftX, cy - s * 0.36);
      ctx.lineTo(shaftX - s * 0.15, cy - s * 0.15);
      ctx.lineTo(shaftX + s * 0.15, cy - s * 0.15);
      ctx.closePath();
      ctx.fill();
    }
    if (bits.left) {
      const by = bits.straight ? cy - s * 0.01 : cy - s * 0.06;
      ctx.beginPath();
      ctx.moveTo(shaftX, by);
      ctx.lineTo(shaftX - s * 0.18, by);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(shaftX - s * 0.33, by);
      ctx.lineTo(shaftX - s * 0.14, by - s * 0.13);
      ctx.lineTo(shaftX - s * 0.14, by + s * 0.13);
      ctx.closePath();
      ctx.fill();
    }
    if (bits.right) {
      const by = bits.straight ? cy - s * 0.01 : cy - s * 0.06;
      ctx.beginPath();
      ctx.moveTo(shaftX, by);
      ctx.lineTo(shaftX + s * 0.18, by);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(shaftX + s * 0.33, by);
      ctx.lineTo(shaftX + s * 0.14, by - s * 0.13);
      ctx.lineTo(shaftX + s * 0.14, by + s * 0.13);
      ctx.closePath();
      ctx.fill();
    }
    ctx.restore();
  }

  function drawOverlay(model, w, h, wideMode) {
    // Unified scale unit `u` anchored to height (on wide 480px -> u=1.0; on tablet 900px -> u~1.38)
    const u = wideMode
      ? clamp(Math.min(w / 1920, h / 480), 0.48, 1.5)
      : clamp(Math.min(w / 1380, h / 780), 0.62, 1.45);
    const padX = Math.round(22 * u);
    const leftW = Math.round(366 * u);
    const leftCx = padX + leftW * 0.5;
    const ko = model.lang === "ko";

    // --- 1. TOP-LEFT TRAFFIC LIGHT PILL ---
    {
      const px = padX;
      const py = Math.round(16 * u);
      const pw = Math.round(98 * u);
      const ph = Math.round(38 * u);
      roundRectPath(ctx, px, py, pw, ph, ph * 0.5);
      ctx.fillStyle = "rgba(22,26,34,0.92)";
      ctx.fill();
      ctx.strokeStyle = "rgba(56,64,80,0.8)";
      ctx.lineWidth = 1.2 * u;
      ctx.stroke();

      const cy = py + ph * 0.5;
      const lenses = [
        [px + 20 * u, model.light.red, RED_LIGHT],
        [px + 49 * u, model.light.yellow, YELLOW_LIGHT],
        [px + 78 * u, model.light.green || model.light.leftArrow, GREEN],
      ];
      for (const [lx, active, col] of lenses) {
        ctx.save();
        if (active) {
          ctx.shadowColor = col;
          ctx.shadowBlur = 12 * u;
          ctx.fillStyle = col;
        } else {
          ctx.fillStyle = "#303540";
        }
        ctx.beginPath();
        ctx.arc(lx, cy, 9.2 * u, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();
      }
      if (model.light.leftArrow) {
        const lx = px + 78 * u;
        ctx.strokeStyle = "#08120c";
        ctx.fillStyle = "#08120c";
        ctx.lineWidth = 2 * u;
        ctx.beginPath();
        ctx.moveTo(lx + 4.5 * u, cy);
        ctx.lineTo(lx - 2.5 * u, cy);
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(lx - 6 * u, cy);
        ctx.lineTo(lx - 1.5 * u, cy - 3.8 * u);
        ctx.lineTo(lx - 1.5 * u, cy + 3.8 * u);
        ctx.closePath();
        ctx.fill();
      }
    }

    // --- 2. LEFT TELEMETRY COLUMN (Speed limit badge, giant speed, cruise row, scale bar, gap bar, status) ---
    {
      const topOffset = wideMode ? 0 : Math.round((h - 480 * u) * 0.16);
      const badgeY = Math.round(74 * u) + topOffset;

      if (model.roadLimitKph !== null && model.roadLimitKph > 0) {
        const limDisp = Math.round(model.isMetric ? model.roadLimitKph : model.roadLimitKph * KPH_TO_MPH);
        const limTxt = String(limDisp);
        ctx.font = `700 ${Math.round(32 * u)}px ${FONT_NUM}`;
        ctx.textBaseline = "middle";
        const lw = ctx.measureText(limTxt).width;
        if (model.speedBadge) {
          ctx.font = `700 ${Math.round(19 * u)}px ${FONT_SANS}`;
          const bw = ctx.measureText(model.speedBadge.text).width;
          const pillW = bw + 20 * u;
          const pillH = 30 * u;
          const totalW = lw + 12 * u + pillW;
          const x0 = leftCx - totalW * 0.5;
          ctx.font = `700 ${Math.round(32 * u)}px ${FONT_NUM}`;
          ctx.fillStyle = WHITE;
          ctx.textAlign = "left";
          ctx.fillText(limTxt, x0, badgeY);
          roundRectPath(ctx, x0 + lw + 12 * u, badgeY - pillH * 0.5, pillW, pillH, 7 * u);
          ctx.fillStyle = model.speedBadge.bg;
          ctx.fill();
          ctx.font = `700 ${Math.round(19 * u)}px ${FONT_SANS}`;
          ctx.fillStyle = "#101216";
          ctx.textAlign = "center";
          ctx.fillText(model.speedBadge.text, x0 + lw + 12 * u + pillW * 0.5, badgeY + 0.5 * u);
        } else {
          ctx.fillStyle = MUTED;
          ctx.textAlign = "center";
          ctx.fillText(limTxt, leftCx, badgeY);
        }
      }

      // Giant Speed Numeral
      const speedY = Math.round(172 * u) + topOffset;
      ctx.font = `700 ${Math.round(138 * u)}px ${FONT_NUM}`;
      ctx.fillStyle = WHITE;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(String(Math.max(0, Math.round(anim.speed))), leftCx, speedY);

      // Cruise Control Row: [v] [^]   80   (steering wheel)
      const rowY = Math.round(284 * u) + topOffset;
      const accelOn = model.engaged && !model.braking;

      // Down chevron circle
      const dcx = padX + 24 * u;
      ctx.fillStyle = model.braking ? "#e67026" : "#20242e";
      ctx.beginPath();
      ctx.arc(dcx, rowY, 20 * u, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = model.braking ? WHITE : "#828a98";
      ctx.lineWidth = 3 * u;
      ctx.lineCap = "round";
      ctx.lineJoin = "round";
      ctx.beginPath();
      ctx.moveTo(dcx - 7 * u, rowY - 3 * u);
      ctx.lineTo(dcx, rowY + 4 * u);
      ctx.lineTo(dcx + 7 * u, rowY - 3 * u);
      ctx.stroke();

      // Up chevron circle
      const ucx = padX + 76 * u;
      ctx.save();
      if (accelOn) {
        ctx.shadowColor = "rgba(50,215,106,0.55)";
        ctx.shadowBlur = 14 * u;
        ctx.fillStyle = GREEN;
      } else {
        ctx.fillStyle = "#20242e";
      }
      ctx.beginPath();
      ctx.arc(ucx, rowY, 20 * u, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
      ctx.strokeStyle = accelOn ? WHITE : "#828a98";
      ctx.lineWidth = 3 * u;
      ctx.beginPath();
      ctx.moveTo(ucx - 7 * u, rowY + 3 * u);
      ctx.lineTo(ucx, rowY - 4 * u);
      ctx.lineTo(ucx + 7 * u, rowY + 3 * u);
      ctx.stroke();

      // Set speed
      const cruiseStr = model.cruiseDisp !== null ? String(Math.round(model.cruiseDisp)) : "--";
      ctx.font = `700 ${Math.round(56 * u)}px ${FONT_NUM}`;
      ctx.fillStyle = model.engaged ? GREEN : MUTED;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(cruiseStr, leftCx, rowY + 1 * u);

      // Rotated Steering Wheel
      const wcx = padX + leftW - 36 * u;
      const wr = 23 * u;
      const wCol = model.latActive ? GREEN : "#666e7c";
      ctx.save();
      ctx.translate(wcx, rowY);
      ctx.rotate((-anim.steer * Math.PI) / 180);
      if (model.latActive) {
        ctx.shadowColor = "rgba(50,215,106,0.5)";
        ctx.shadowBlur = 10 * u;
      }
      ctx.strokeStyle = wCol;
      ctx.lineWidth = 3.8 * u;
      ctx.beginPath();
      ctx.arc(0, 0, wr, 0, Math.PI * 2);
      ctx.stroke();
      ctx.fillStyle = wCol;
      ctx.beginPath();
      ctx.arc(0, 0, 4.6 * u, 0, Math.PI * 2);
      ctx.fill();
      for (const deg of [0, 180, 90]) {
        const rad = (deg * Math.PI) / 180;
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(Math.cos(rad) * (wr - 2 * u), Math.sin(rad) * (wr - 2 * u));
        ctx.stroke();
      }
      ctx.restore();

      // Speed Scale Bar
      const barY = Math.round(334 * u) + topOffset;
      const maxScale = model.isMetric ? 200 : 120;
      roundRectPath(ctx, padX, barY, leftW, 5 * u, 2.5 * u);
      ctx.fillStyle = "#242a36";
      ctx.fill();
      const sFrac = clamp(anim.speed / maxScale, 0, 1);
      if (sFrac > 0.005) {
        roundRectPath(ctx, padX, barY, Math.max(6 * u, leftW * sFrac), 5 * u, 2.5 * u);
        ctx.fillStyle = model.engaged ? "#2e86ff" : "#8c98aa";
        ctx.fill();
      }
      if (model.roadLimitKph !== null && model.roadLimitKph > 0) {
        const lDisp = model.isMetric ? model.roadLimitKph : model.roadLimitKph * KPH_TO_MPH;
        const lx = padX + leftW * clamp(lDisp / maxScale, 0, 1);
        roundRectPath(ctx, lx - 2 * u, barY - 4 * u, 4 * u, 13 * u, 1.5 * u);
        ctx.fillStyle = CRIMSON;
        ctx.fill();
      }
      if (model.cruiseDisp !== null && model.cruiseDisp > 0) {
        const cxTick = padX + leftW * clamp(model.cruiseDisp / maxScale, 0, 1);
        roundRectPath(ctx, cxTick - 2 * u, barY - 5 * u, 4 * u, 15 * u, 1.5 * u);
        ctx.fillStyle = WHITE;
        ctx.fill();
      }
      const ticks = model.isMetric ? ["0", "50", "100", "150", "200"] : ["0", "30", "60", "90", "120"];
      ctx.font = `600 ${Math.round(15 * u)}px ${FONT_NUM}`;
      ctx.fillStyle = DIM;
      ctx.textBaseline = "middle";
      for (let i = 0; i < ticks.length; i += 1) {
        ctx.textAlign = i === 0 ? "left" : (i === 4 ? "right" : "center");
        ctx.fillText(ticks[i], padX + leftW * (i / 4), barY + 21 * u);
      }

      // 4-Segment Follow Gap Bar
      const gapY = Math.round(382 * u) + topOffset;
      const segGap = 10 * u;
      const segW = (leftW - segGap * 3) / 4;
      for (let i = 0; i < 4; i += 1) {
        const sx = padX + i * (segW + segGap);
        roundRectPath(ctx, sx, gapY, segW, 13 * u, 6.5 * u);
        ctx.fillStyle = (i + 1) <= model.gap ? SKY : "#262b36";
        ctx.fill();
      }

      // Bottom-Left Status + Right %
      const statusY = wideMode ? Math.round(436 * u) : Math.min(h - 32 * u, gapY + 56 * u);
      let statusLabel = ko ? "주행 대기" : "Standby";
      if (model.wvActive) {
        const intentMap = ko
          ? ["월드뷰 주행", "좌측 차로변경", "우측 차로변경", "자동 좌회전", "자동 우회전", "신호·정지 제어"]
          : ["WorldView", "Lane Left", "Lane Right", "Auto Left", "Auto Right", "Stop Control"];
        statusLabel = intentMap[model.wvIntent] || intentMap[0];
      } else if (model.engaged || model.latActive) {
        statusLabel = ko ? "자동주행" : "Autopilot";
      }
      ctx.font = `600 ${Math.round(24 * u)}px ${FONT_SANS}`;
      ctx.fillStyle = model.wvActive ? SKY : (model.engaged ? "#d4dce8" : MUTED);
      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillText(statusLabel, padX, statusY);

      if (model.bottomPct !== null) {
        ctx.font = `700 ${Math.round(28 * u)}px ${FONT_NUM}`;
        ctx.fillStyle = WHITE;
        ctx.textAlign = "right";
        ctx.fillText(`${Math.round(clamp(model.bottomPct, 0, 100))}%`, padX + leftW, statusY);
      }
    }

    // --- 3. MID-LEFT FLOATING SPEED LIMIT / CAMERA SIGN ---
    if (model.roadLimitKph !== null && model.roadLimitKph > 0) {
      const scx = wideMode ? Math.round(520 * u) : Math.round(padX + leftW + Math.min(82 * u, w * 0.062));
      const scy = wideMode ? Math.round(180 * u) : Math.round(h * 0.25);
      const r = (wideMode ? 62 : 56) * u;

      ctx.save();
      ctx.shadowColor = "rgba(228,36,72,0.38)";
      ctx.shadowBlur = 18 * u;
      ctx.fillStyle = CRIMSON;
      ctx.beginPath();
      ctx.arc(scx, scy, r, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();

      ctx.fillStyle = "#f8fafc";
      ctx.beginPath();
      ctx.arc(scx, scy, r - 13 * u, 0, Math.PI * 2);
      ctx.fill();

      const limStr = String(Math.round(model.isMetric ? model.roadLimitKph : model.roadLimitKph * KPH_TO_MPH));
      ctx.font = `800 ${Math.round((limStr.length >= 3 ? 46 : 56) * u)}px ${FONT_NUM}`;
      ctx.fillStyle = "#12161c";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(limStr, scx, scy + 2 * u);

      if (model.sdiDistM !== null && model.sdiDistM > 0) {
        const dParts = formatDistanceParts(model.sdiDistM, model.isMetric);
        ctx.font = `700 ${Math.round(40 * u)}px ${FONT_NUM}`;
        ctx.fillStyle = WHITE;
        ctx.fillText(`${dParts.num}${dParts.unit}`, scx, scy + 92 * u);
        ctx.font = `600 ${Math.round(21 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = MUTED;
        ctx.fillText(model.sdiLabel, scx, scy + 132 * u);
      } else {
        ctx.font = `600 ${Math.round(21 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = MUTED;
        ctx.fillText(ko ? "제한속도" : "LIMIT", scx, scy + 90 * u);
      }
    }

    // --- 4. TOP-CENTER FLOATING LANE GUIDANCE BAR ---
    if (model.lanesBar?.items?.length) {
      const items = model.lanesBar.items;
      const cellW = 54 * u;
      const cellH = 60 * u;
      const gap = 8 * u;
      const totalW = items.length * cellW + (items.length - 1) * gap;
      const x0 = w * 0.5 - totalW * 0.5;
      const y0 = 14 * u;
      for (let i = 0; i < items.length; i += 1) {
        const it = items[i];
        const x = x0 + i * (cellW + gap);
        if (it.recommended) {
          ctx.save();
          ctx.shadowColor = "rgba(28,124,255,0.45)";
          ctx.shadowBlur = 12 * u;
          roundRectPath(ctx, x, y0, cellW, cellH, 10 * u);
          ctx.fillStyle = BLUE;
          ctx.fill();
          ctx.restore();
        }
        drawLaneArrow(x + cellW * 0.5, y0 + cellH * 0.5, cellW, it.turnCode, it.recommended ? WHITE : "#7c8494");
        if (i === model.lanesBar.currentIndex) {
          roundRectPath(ctx, x + 12 * u, y0 + cellH + 4 * u, cellW - 24 * u, 3.5 * u, 2 * u);
          ctx.fillStyle = it.recommended ? "#bee2ff" : SKY;
          ctx.fill();
        }
      }
    }

    // --- 5. BOTTOM-CENTER FLOATING FROSTED ETA / WORLDVIEW PILL ---
    {
      const pillW = Math.min(w * 0.44, 438 * u);
      const pillH = 54 * u;
      const px = w * 0.5 - pillW * 0.5;
      const py = h - pillH - 14 * u;
      const midY = py + pillH * 0.5;
      roundRectPath(ctx, px, py, pillW, pillH, 14 * u);
      ctx.fillStyle = "rgba(20,24,32,0.92)";
      ctx.fill();
      ctx.strokeStyle = "rgba(62,72,90,0.85)";
      ctx.lineWidth = 1.2 * u;
      ctx.stroke();

      ctx.textBaseline = "middle";
      if (model.eta) {
        const now = new Date();
        const arrival = new Date(now.getTime() + model.eta.remainingTimeSec * 1000);
        const etaStr = model.clockOverride ? "8:18" : formatClockHM(arrival);
        const mins = Math.max(1, Math.round(model.eta.remainingTimeSec / 60));
        const dur = mins >= 60
          ? (ko ? `(${Math.floor(mins / 60)}시간 ${mins % 60}분)` : `(${Math.floor(mins / 60)}h ${mins % 60}m)`)
          : (ko ? `(${mins}분)` : `(${mins}m)`);
        const dist = formatDistanceParts(model.eta.remainingDistanceM, model.isMetric);

        ctx.font = `600 ${Math.round(21 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = MUTED;
        ctx.textAlign = "left";
        ctx.fillText(ko ? "도착" : "ETA", px + 30 * u, midY + 1 * u);

        ctx.font = `700 ${Math.round(29 * u)}px ${FONT_NUM}`;
        ctx.fillStyle = WHITE;
        ctx.fillText(etaStr, px + 84 * u, midY);

        ctx.font = `500 ${Math.round(21 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = MUTED;
        ctx.fillText(dur, px + 168 * u, midY + 1 * u);

        ctx.font = `700 ${Math.round(29 * u)}px ${FONT_NUM}`;
        ctx.fillStyle = WHITE;
        ctx.textAlign = "right";
        ctx.fillText(dist.num, px + pillW - 68 * u, midY);

        ctx.font = `500 ${Math.round(20 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = MUTED;
        ctx.fillText(dist.unit, px + pillW - 26 * u, midY + 2 * u);
      } else {
        const modeTxt = model.wvActive
          ? (ko ? "월드뷰 주행" : "WorldView Active")
          : (model.hasLiveData ? (ko ? "전방 인식 주행" : "Autopilot View") : (ko ? "주행 데이터 대기 중" : "Waiting for data"));
        const info = `${modeTxt}  ·  ${ko ? `전방 ${model.vehicles.length}대` : `${model.vehicles.length} Objects`}`;
        ctx.font = `600 ${Math.round(22 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = "#d6deea";
        ctx.textAlign = "center";
        ctx.fillText(info, w * 0.5, midY);
      }
    }

    // --- 6. TOP-RIGHT COMPACT STRIP (EV% | Temp | Clock) ---
    {
      const cy = 34 * u;
      let rx = w - padX;
      const clockStr = model.clockOverride || formatClockHM(new Date());
      ctx.font = `700 ${Math.round(28 * u)}px ${FONT_NUM}`;
      ctx.fillStyle = WHITE;
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      ctx.fillText(clockStr, rx, cy);
      rx -= ctx.measureText(clockStr).width + 16 * u;

      if (model.tempC !== null) {
        ctx.strokeStyle = "#404856";
        ctx.lineWidth = 1.5 * u;
        ctx.beginPath();
        ctx.moveTo(rx, cy - 11 * u);
        ctx.lineTo(rx, cy + 11 * u);
        ctx.stroke();
        rx -= 14 * u;

        const tStr = `${Math.round(model.tempC)}°`;
        ctx.fillStyle = WHITE;
        ctx.fillText(tStr, rx, cy);
        rx -= ctx.measureText(tStr).width + 14 * u;

        // Thermometer icon
        ctx.strokeStyle = "#b0bac8";
        ctx.lineWidth = 3.8 * u;
        ctx.lineCap = "round";
        ctx.beginPath();
        ctx.moveTo(rx, cy - 10 * u);
        ctx.lineTo(rx, cy + 5 * u);
        ctx.stroke();
        ctx.fillStyle = "#b0bac8";
        ctx.beginPath();
        ctx.arc(rx, cy + 7.5 * u, 5 * u, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillStyle = SKY;
        ctx.beginPath();
        ctx.arc(rx, cy + 7.5 * u, 2.5 * u, 0, Math.PI * 2);
        ctx.fill();
        rx -= 20 * u;
      }

      if (model.batteryPct !== null) {
        ctx.strokeStyle = "#404856";
        ctx.lineWidth = 1.5 * u;
        ctx.beginPath();
        ctx.moveTo(rx, cy - 11 * u);
        ctx.lineTo(rx, cy + 11 * u);
        ctx.stroke();
        rx -= 14 * u;

        const soc = Math.round(clamp(model.batteryPct, 0, 100));
        const sStr = `${soc}%`;
        ctx.fillStyle = WHITE;
        ctx.fillText(sStr, rx, cy);
        rx -= ctx.measureText(sStr).width + 20 * u;

        // EV ring + bolt
        const br = 13 * u;
        ctx.strokeStyle = "#2c323e";
        ctx.lineWidth = 3 * u;
        ctx.beginPath();
        ctx.arc(rx, cy, br, 0, Math.PI * 2);
        ctx.stroke();
        ctx.strokeStyle = soc < 20 ? AMBER : GREEN;
        ctx.beginPath();
        ctx.arc(rx, cy, br, -Math.PI * 0.5, -Math.PI * 0.5 + (Math.max(0.06, soc / 100) * Math.PI * 2));
        ctx.stroke();
        ctx.fillStyle = WHITE;
        ctx.beginPath();
        ctx.moveTo(rx + 1.5 * u, cy - 7 * u);
        ctx.lineTo(rx - 4.5 * u, cy + 0.5 * u);
        ctx.lineTo(rx + 0.5 * u, cy + 0.5 * u);
        ctx.lineTo(rx - 1.5 * u, cy + 7 * u);
        ctx.lineTo(rx + 4.5 * u, cy - 0.5 * u);
        ctx.lineTo(rx - 0.5 * u, cy - 0.5 * u);
        ctx.closePath();
        ctx.fill();
      }
    }

    // --- 7. MID-RIGHT TBT NAVIGATION BLOCK ---
    const rightX = w - Math.round(396 * u);
    if (model.tbt) {
      const tbtY = wideMode ? 124 * u : Math.round(134 * u);
      drawTurnArrowVector(model.tbt.turnType, rightX + 34 * u, tbtY + 6 * u, 54 * u, WHITE);

      const dParts = formatDistanceParts(model.tbt.distanceM, model.isMetric);
      ctx.font = `700 ${Math.round(54 * u)}px ${FONT_NUM}`;
      ctx.fillStyle = WHITE;
      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillText(dParts.num, rightX + 86 * u, tbtY - 4 * u);
      const dw = ctx.measureText(dParts.num).width;
      ctx.font = `600 ${Math.round(26 * u)}px ${FONT_SANS}`;
      ctx.fillStyle = MUTED;
      ctx.fillText(dParts.unit, rightX + 86 * u + dw + 4 * u, tbtY + 5 * u);

      if (model.tbt.next) {
        const nx = w - Math.round(118 * u);
        drawTurnArrowVector(model.tbt.next.turnType, nx - 12 * u, tbtY - 4 * u, 24 * u, "#d4dce8");
        const np = formatDistanceParts(model.tbt.next.distanceM, model.isMetric);
        ctx.font = `600 ${Math.round(23 * u)}px ${FONT_NUM}`;
        ctx.fillStyle = WHITE;
        ctx.textAlign = "left";
        ctx.fillText(`${np.num}${np.unit}`, nx + 10 * u, tbtY - 4 * u);
      }

      if (model.tbt.text) {
        ctx.font = `600 ${Math.round(24 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = "#cad2de";
        ctx.textAlign = "left";
        ctx.fillText(model.tbt.text, rightX + 86 * u, tbtY + 42 * u, 290 * u);
      }
    }

    // --- 8. COMPACT RIGHT CONTEXT PILL (Lead / WorldView Intent) ---
    {
      const lead = model.vehicles.find((v) => v.primary);
      const py = wideMode ? Math.round(342 * u) : Math.round(h - 126 * u);
      const pw = Math.round(364 * u);
      const ph = Math.round(46 * u);
      const px = w - padX - pw;
      const midY = py + ph * 0.5;
      let pillLabel = null;
      let accent = null;
      if (model.wvActive && model.wvIntent > 0) {
        const map = ko
          ? ["", "좌측 차로변경", "우측 차로변경", "교차로 좌회전", "교차로 우회전", "정지 / 양보"]
          : ["", "Left Lane Change", "Right Lane Change", "Left Turn", "Right Turn", "Stop / Yield"];
        pillLabel = map[model.wvIntent] || null;
        accent = model.wvIntent >= 5 ? AMBER : SKY;
      } else if (lead) {
        const dp = formatDistanceParts(lead.x, model.isMetric);
        pillLabel = ko ? `선행차  ${dp.num}${dp.unit}` : `Lead  ${dp.num}${dp.unit}`;
      }
      if (pillLabel) {
        roundRectPath(ctx, px, py, pw, ph, 12 * u);
        ctx.fillStyle = "rgba(18,22,30,0.92)";
        ctx.fill();
        ctx.strokeStyle = accent ? accent : "rgba(54,64,82,0.85)";
        ctx.lineWidth = 1.2 * u;
        ctx.stroke();
        if (accent) {
          ctx.fillStyle = accent;
          ctx.beginPath();
          ctx.arc(px + 20 * u, midY, 5.5 * u, 0, Math.PI * 2);
          ctx.fill();
        }
        ctx.font = `600 ${Math.round(21 * u)}px ${FONT_SANS}`;
        ctx.fillStyle = accent ? WHITE : "#c4cedc";
        ctx.textAlign = "left";
        ctx.textBaseline = "middle";
        ctx.fillText(pillLabel, px + (accent ? 36 * u : 18 * u), midY);
      }

      if (model.wvConnected) {
        const alignTxt = model.wvAlign === 0 ? "WV MAP LOCKED" : (model.wvAlign === 1 ? "WV MAP COARSE" : "WV VISION");
        ctx.font = `600 ${Math.round(17 * u)}px ${FONT_NUM}`;
        ctx.fillStyle = DIM;
        ctx.textAlign = "right";
        ctx.textBaseline = "middle";
        ctx.fillText(alignTxt, w - padX, wideMode ? Math.round(438 * u) : h - 32 * u);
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

    ctx.save();
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = OBSIDIAN;
    ctx.fillRect(0, 0, cssW, cssH);

    const wideMode = cssW / Math.max(1, cssH) >= 2.05;
    drawRoadScene(model, cssW, cssH, wideMode, nowMs * 0.001);
    drawOverlay(model, cssW, cssH, wideMode);
    ctx.restore();
    return true;
  }

  return Object.freeze({ render });
}
