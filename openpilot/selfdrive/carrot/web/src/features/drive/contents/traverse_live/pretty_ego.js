// The same ego frames and lamp regions as the external HUD (cluster_layout2_draw.py).
// CarName comes with the existing vehicle-card request. No CarParams or VIN is streamed.
import { EGO_DEPTH, project, signalSides, spriteRect } from './pretty_model.js';

export function egoModel(name) {
  if (name === 'CHEVROLET_TRAVERSE') return 'traverse';
  if (name === 'CHEVROLET_BOLT' || String(name).startsWith('CHEVROLET_BOLT_')) return 'bolt';
  return 'generic';
}

export function egoState(st, t) {
  const cs = st.cs, model = st.egoModel;
  if (!model || model === 'generic') return null;
  if (t - st.rx.raw >= 1.5 || cs.canReady === false) {
    return { model, brake: false, lamps: 0, reverse: false, hazard: false, left: false, right: false };
  }
  // Only the supported vehicles use this BCM frame. Ignore echoed frames and expire a lost 1 Hz signal.
  const packet = st.frame(0, 0x140, t, 3);
  const bcm = packet && (model === 'bolt' ? packet.length === 4 : packet.length >= 3) ? packet : null;
  const flags = bcm?.[0] ?? 0;
  return { model, brake: bcm ? !!(flags & 0x40) : !!(cs.brakeLamp ?? cs.brake),
    lamps: flags & 0x80 ? 3 : flags & 0x10 ? 2 : flags & 2 ? 1 : 0,
    reverse: cs.gear === 'R', hazard: !!(bcm?.[2] & 0x80) || !!cs.hz, left: !!cs.lb, right: !!cs.rb };
}

export function lampLevels(state, signals) {
  const [left, right] = signalSides(state);
  const brake = Number(state.brake), bolt = state.model === 'bolt';
  const tail = state.lamps > 0 ? (bolt ? 0.72 : 0.38) : 0;
  // The rear red turn signal takes over only its own side, never the high stop lamp.
  const side = (on, light) => Math.max(bolt ? 0 : tail, on ? (light?.lit ?? 0) : brake);
  return { left: side(left, signals?.left), right: side(right, signals?.right), stop: brake,
    tail, reverse: Number(bolt && state.reverse) };
}

export async function loadEgo(doc, base, model, loadImage) {
  if (model !== 'bolt' && model !== 'traverse') return null;
  const root = base + 'ego_' + model;
  const [body, mask] = await Promise.all([loadImage(doc, root + '.png?v=1'), loadImage(doc, root + '_lamp.png?v=1')]);
  const w = body.naturalWidth, h = body.naturalHeight;
  if (w !== mask.naturalWidth || h !== mask.naturalHeight || !w || !h) return null;
  // Tint once on load. The dashboard composites only the active strips at frame time.
  const glow = doc.createElement('canvas');
  glow.width = w; glow.height = h;
  const ctx = glow.getContext('2d');
  ctx.drawImage(mask, 0, 0);
  ctx.globalCompositeOperation = 'source-in';
  ctx.fillStyle = 'rgb(255,59,59)';
  ctx.fillRect(0, 0, w, h);
  if (model === 'bolt') {
    ctx.globalCompositeOperation = 'source-atop';
    ctx.fillStyle = 'rgb(218,236,255)';
    ctx.fillRect(0, 270, w, h - 270);
  }
  return { model, body, glow, w, h, ax: w / 2, ay: h, ppm: 160 / 0.88 };
}

export function drawEgo(ctx, vp, sprite, state, signals) {
  const [x, y, w, h] = spriteRect(vp, sprite, 0, EGO_DEPTH);
  const l = lampLevels(state, signals);
  ctx.drawImage(sprite.body, x, y, w, h);
  ctx.save();
  ctx.globalCompositeOperation = 'lighter';
  const part = (u, v, width, height, level) => {
    if (!(level > 0)) return;
    ctx.globalAlpha = level;
    ctx.drawImage(sprite.glow, u, v, width, height, x + u * w / sprite.w, y + v * h / sprite.h,
      width * w / sprite.w, height * h / sprite.h);
  };
  if (sprite.model === 'bolt') {
    part(0, 0, 324, 119, l.stop);
    part(0, 119, 324, 87, l.tail);
    part(0, 206, 162, 64, l.left);
    part(162, 206, 162, 64, l.right);
    part(0, 270, 324, 46, l.reverse);
  } else {
    const cut = sprite.w * 0.35;
    part(0, 0, cut, sprite.h, l.left * 0.85);
    part(cut, 0, sprite.w - cut * 2, sprite.h, l.stop * 0.85);
    part(sprite.w - cut, 0, cut, sprite.h, l.right * 0.85);
  }
  ctx.restore();
}

export function drawBeams(ctx, vp, lamps) {
  if (!(lamps >= 2)) return;
  const high = lamps === 3, reach = high ? 92 : 52, spread = high ? 6.5 : 4.6;
  const [cx, near] = project(vp, 0, 1.5), [edge, far] = project(vp, spread, reach);
  const half = Math.max(Math.abs(edge - cx), Math.abs(project(vp, high ? 3.5 : 2.8, 9)[0] - cx));
  ctx.save();
  ctx.translate(cx, near);
  ctx.scale(half, near - far);
  const gradient = ctx.createRadialGradient(0, -0.5, 0, 0, -0.5, 0.5);
  gradient.addColorStop(0, high ? 'rgba(198,224,255,0.27)' : 'rgba(213,230,255,0.19)');
  gradient.addColorStop(1, 'rgba(210,230,255,0)');
  ctx.fillStyle = gradient;
  ctx.scale(2, 1);
  ctx.fillRect(-0.5, -1, 1, 1);
  ctx.restore();
}
