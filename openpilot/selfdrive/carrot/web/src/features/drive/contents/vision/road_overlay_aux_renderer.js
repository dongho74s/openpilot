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
  const getParams = typeof options.getParams === "function" ? options.getParams : () => ({});
  const pathZOffset = finiteNumber(options.pathZOffset, 1.22);
  const geometry = options.geometry || {};
  const ui = options.ui || {};

  if (
    typeof geometry.buildVerticalRibbon !== "function"
    || typeof geometry.drawPolygon !== "function"
    || typeof geometry.samplePathY !== "function"
    || typeof geometry.interpolate !== "function"
    || typeof geometry.projectPoint !== "function"
    || typeof geometry.drawPolyline !== "function"
    || typeof ui.getScale !== "function"
    || typeof ui.displayDistance !== "function"
    || typeof ui.clampTextAnchor !== "function"
    || typeof ui.drawText !== "function"
  ) {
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

    // Steady normally; blink only while attempting a lane change that way.
    const blink = 0.65 + 0.35 * Math.sin(2 * Math.PI * 1.5 * Date.now() / 1000);
    const redFor = (side) => {
      const attempt = (laneChangeState === 1 && laneChangeDirection === (side < 0 ? 1 : 2))
        || (Boolean(side < 0 ? carState?.leftBlinker : carState?.rightBlinker) && !(carState?.leftBlinker && carState?.rightBlinker));
      const pulse = attempt ? blink : 1;
      return [`rgba(255, 45, 45, ${(0.42 * pulse).toFixed(3)})`, `rgba(255, 45, 45, ${(0.85 * pulse).toFixed(3)})`];
    };
    const greenFill = "rgba(0, 204, 0, 0.36)";
    const greenStroke = "rgba(0, 204, 0, 0.80)";
    // The neighbouring lane floor beside the car (centre ±3.4 m, one lane
    // wide), painted red while that blind spot is occupied. Falls back to
    // the old vertical barrier when no floor ribbon builder is wired.
    const drawFloor = (side, fill, stroke) => {
      const built = typeof geometry.buildRibbon === "function"
        ? geometry.buildRibbon(calibTransform, modelPath, 1.7, 0.02, 40, false, side * 3.4)
        : geometry.buildVerticalRibbon(calibTransform, modelPath, side * 1.7, 1.15, 0.60, 40);
      const ribbon = Array.isArray(built) ? built : built?.polygon;
      if (!ribbon || ribbon.length < 8) return;
      geometry.drawPolygon(ribbon, fill, stroke, 1.2);
    };

    if (leftBlindspot) drawFloor(-1, ...redFor(-1));
    else if (leftAssistWarn) drawFloor(-1, greenFill, greenStroke);

    if (rightBlindspot) drawFloor(1, ...redFor(1));
    else if (rightAssistWarn) drawFloor(1, greenFill, greenStroke);
  }

  function drawProjectedTfMarker(modelPath, longitudinalPlan, calibTransform, videoWidth, videoHeight) {
    if (finiteNumber(getParams().ShowPathEnd, 0) <= 0) return;

    const tfDistance = finiteNumber(longitudinalPlan?.desiredDistance, 0);
    if (!Number.isFinite(tfDistance) || tfDistance <= 0) return;

    const xs = Array.isArray(modelPath?.x) ? modelPath.x : [];
    if (xs.length < 2) return;
    const lastX = finiteNumber(xs[xs.length - 1], 0);
    if (!lastX || tfDistance > lastX) return;

    const lineY = geometry.samplePathY(modelPath, tfDistance);
    const lineZ = geometry.interpolate(tfDistance, xs, Array.isArray(modelPath?.z) ? modelPath.z : []);
    if (!Number.isFinite(lineY) || !Number.isFinite(lineZ)) return;

    const left = geometry.projectPoint(calibTransform, tfDistance, lineY - 1.0, lineZ + pathZOffset);
    const right = geometry.projectPoint(calibTransform, tfDistance, lineY + 1.0, lineZ + pathZOffset);
    if (!left || !right) return;

    const uiScale = ui.getScale(videoWidth, videoHeight);
    geometry.drawPolyline([left, right], "rgba(255,255,255,0.92)", Math.max(3.0 * uiScale, 1.6));
    const labelText = `${tfDistance.toFixed(0)} m`;
    const labelFontSize = Math.max(20 * uiScale, 12);
    const labelAnchor = ui.clampTextAnchor(
      { x: right.x + 10, y: right.y - 4 },
      labelText,
      labelFontSize,
      videoWidth,
      videoHeight,
    );
    ui.drawText(labelText, labelAnchor.x, labelAnchor.y, {
      fontSize: labelFontSize,
      fontWeight: 800,
      align: "left",
      strokeWidth: Math.max(3.4 * uiScale, 1.8),
    });
  }

  return Object.freeze({ drawBlindspotBarriers, drawProjectedTfMarker });
}

export const DriveVisionRoadOverlayAuxRenderer = Object.freeze({
  create: createRoadOverlayAuxRenderer,
});

export function installDriveVisionRoadOverlayAuxRendererFacade(target = globalThis) {
  target.DriveVisionRoadOverlayAuxRenderer = DriveVisionRoadOverlayAuxRenderer;
  return DriveVisionRoadOverlayAuxRenderer;
}
