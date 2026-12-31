function finiteNumber(value, fallback = 0) {
  const number = Number(value);
  return Number.isFinite(number) ? number : fallback;
}

function hasNearbyAssistLead(lead, speedMps) {
  const speed = finiteNumber(speedMps, 0);
  if (speed <= 0) return false;
  const threshold = speed * 3.0;
  return Boolean(lead?.status)
    && finiteNumber(lead?.dRel, Infinity) > 0
    && finiteNumber(lead?.dRel, Infinity) < threshold;
}

export function createRoadOverlayAuxRenderer(options = {}) {
  const geometry = options.geometry || {};

  if (typeof geometry.buildVerticalRibbon !== "function" || typeof geometry.drawPolygon !== "function") {
    return null;
  }

  function drawBlindspotBarriers(modelPath, overlayState, hudState, calibTransform) {
    if (!modelPath || !Array.isArray(modelPath.x) || modelPath.x.length < 2) return;

    const radarState = overlayState?.radarState || {};
    const carState = hudState?.carState || {};
    const lateralPlan = overlayState?.lateralPlan || {};
    const speedMps = finiteNumber(carState?.vEgo, finiteNumber(carState?.vEgoCluster, 0));
    const laneChangeState = finiteNumber(lateralPlan?.laneChangeState, 0);
    const laneChangeDirection = finiteNumber(lateralPlan?.laneChangeDirection, 0);
    const leftBlindspot = Boolean(carState?.leftBlindspot);
    const rightBlindspot = Boolean(carState?.rightBlindspot);
    const leftAssistWarn = !leftBlindspot
      && laneChangeState === 1
      && laneChangeDirection === 1
      && hasNearbyAssistLead(radarState?.leadLeft, speedMps);
    const rightAssistWarn = !rightBlindspot
      && laneChangeState === 1
      && laneChangeDirection === 2
      && hasNearbyAssistLead(radarState?.leadRight, speedMps);
    if (!leftBlindspot && !rightBlindspot && !leftAssistWarn && !rightAssistWarn) return;

    const goldFill = "rgba(255, 215, 0, 0.48)";
    const goldStroke = "rgba(255, 215, 0, 0.84)";
    const greenFill = "rgba(0, 204, 0, 0.44)";
    const greenStroke = "rgba(0, 204, 0, 0.80)";
    const drawRibbon = (shift, fill, stroke) => {
      const ribbon = geometry.buildVerticalRibbon(calibTransform, modelPath, shift, 1.15, 0.60, 40);
      if (ribbon.length < 8) return;
      geometry.drawPolygon(ribbon, fill, stroke, 1.2);
    };

    if (leftBlindspot) drawRibbon(-1.7, goldFill, goldStroke);
    else if (leftAssistWarn) drawRibbon(-1.7, greenFill, greenStroke);

    if (rightBlindspot) drawRibbon(1.7, goldFill, goldStroke);
    else if (rightAssistWarn) drawRibbon(1.7, greenFill, greenStroke);
  }

  return Object.freeze({ drawBlindspotBarriers });
}

export const DriveVisionRoadOverlayAuxRenderer = Object.freeze({
  create: createRoadOverlayAuxRenderer,
});

export function installDriveVisionRoadOverlayAuxRendererFacade(target = globalThis) {
  target.DriveVisionRoadOverlayAuxRenderer = DriveVisionRoadOverlayAuxRenderer;
  return DriveVisionRoadOverlayAuxRenderer;
}
