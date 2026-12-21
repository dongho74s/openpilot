import test from 'node:test';
import assert from 'node:assert/strict';
import { createRoadOverlayAuxRenderer } from '../src/features/drive/contents/vision/road_overlay_aux_renderer.js';

test('TF marker follows the published distance and labels metres', () => {
  const labels = [], positions = [];
  const renderer = createRoadOverlayAuxRenderer({
    getParams: () => ({ ShowPathEnd: 1 }),
    geometry: {
      buildVerticalRibbon() {}, drawPolygon() {}, samplePathY: () => 0, interpolate: () => 0,
      projectPoint: (_calib, distance, y) => ({ x: distance, y }),
      drawPolyline: (points) => positions.push(points[0].x),
    },
    ui: {
      getScale: () => 1, displayDistance: value => value * 3.28,
      clampTextAnchor: point => point, drawText: text => labels.push(text),
    },
  });
  for (const desiredDistance of [25.1, 35.4, 0, 101]) {
    renderer.drawProjectedTfMarker({ x: [0, 100], y: [0, 0], z: [0, 0] }, { desiredDistance }, null, 1920, 1080);
  }
  assert.deepEqual(positions, [25.1, 35.4]);
  assert.deepEqual(labels, ['25 m', '35 m']);
});

test('blind spot paints the neighbouring lane floor red', () => {
  const drawn = [], ribbons = [];
  const renderer = createRoadOverlayAuxRenderer({
    geometry: {
      buildRibbon: (_c, _p, half, z, dist, _inv, shift) => {
        ribbons.push({ half, z, dist, shift });
        return { polygon: Array.from({ length: 8 }, (_, i) => ({ x: i, y: i })) };
      },
      buildVerticalRibbon: () => { throw new Error('floor ribbon expected'); },
      drawPolygon: (_pts, fill, stroke) => drawn.push({ fill, stroke }),
      samplePathY: () => 0, interpolate: () => 0,
      projectPoint: () => ({ x: 0, y: 0 }), drawPolyline() {},
    },
    ui: { getScale: () => 1, displayDistance: v => v, clampTextAnchor: p => p, drawText() {} },
  });
  renderer.drawBlindspotBarriers({ x: [0, 50], y: [0, 0], z: [0, 0] }, {},
    { carState: { leftBlindspot: true, rightBlindspot: false, vEgo: 20 } }, null);
  assert.deepEqual(ribbons, [{ half: 1.7, z: 0.02, dist: 40, shift: -3.4 }]);
  assert.match(drawn[0].fill, /255, 45, 45/);
});
