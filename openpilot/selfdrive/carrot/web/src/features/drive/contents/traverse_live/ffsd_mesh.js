// Vehicles as meshes for FFSD mode's 3D road: reads assets/pretty/*_mesh.bin (tools/gen_clay_mesh.py, tools/gen_ego_mesh.py).
// 'HLM1', uint32 header length, JSON header, data; x ahead, y left, z up in steps of `unit`, from the middle of the car on the road.

export const LAMPS = Object.freeze({ left: 1, right: 2, brake: 3, head: 4 });

/** Several parts as one: { position (Int16 x 4), normal (Int8 x 4) | null, light, shine (Uint8), paint (Uint8 x 4: colour, gloss),
 * uv (Uint16 x 2, from the picture's upper left corner) | null, lamp (Uint8: LAMPS), index }. */
function joined(buffer, from, parts) {
  const count = parts.reduce((n, p) => n + p.vertices, 0), corners = parts.reduce((n, p) => n + p.triangles * 3, 0), all = (name) => parts.every((p) => Number.isInteger(p[name]));
  const out = { count, position: new Int16Array(count * 4), normal: all('nrm') ? new Int8Array(count * 4) : null, uv: all('uv') ? new Uint16Array(count * 2) : null,
    light: new Uint8Array(count).fill(255), shine: new Uint8Array(count), paint: new Uint8Array(count * 4), lamp: new Uint8Array(count), index: new (count > 65535 ? Uint32Array : Uint16Array)(corners) };
  let v = 0, i = 0;
  for (const p of parts) {
    const n = p.vertices, faces = new Uint16Array(buffer, from + p.idx, p.triangles * 3);
    out.position.set(new Int16Array(buffer, from + p.pos, n * 4), v * 4);
    if (out.normal) out.normal.set(new Int8Array(buffer, from + p.nrm, n * 4), v * 4);
    if (out.uv) out.uv.set(new Uint16Array(buffer, from + p.uv, n * 2), v * 2);
    for (const name of ['light', 'shine']) if (Number.isInteger(p[name])) out[name].set(new Uint8Array(buffer, from + p[name], n), v);
    const paint = [...(p.color || [1, 1, 1]), p.gloss || 0].map((c) => Math.round(Math.max(0, Math.min(1, c)) * 255));
    for (let k = 0; k < n; k++) out.paint.set(paint, (v + k) * 4);
    out.lamp.fill(LAMPS[p.lamp] || 0, v, v + n);
    for (let k = 0; k < faces.length; k++) out.index[i + k] = faces[k] + v;
    v += n; i += faces.length;
  }
  return out;
}

/** { scale (metres to a step), length, width, height, skin, glow (names of its pictures, or null), body, over (joined() of its parts; with a
 * skin the lamps are apart, to be drawn over the body in the light of `glow`), lamps: { left: [x, y, z], ... } in metres }. */
export function readMesh(buffer) {
  const head = new DataView(buffer);
  if (buffer.byteLength < 8 || head.getUint32(0, false) !== 0x484C4D31) throw new Error('not a vehicle mesh');
  const from = 8 + head.getUint32(4, true), info = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 8, from - 8))), skin = info.skin && info.glow ? info.skin : null, lamps = {};
  for (const p of info.parts) {
    if (!LAMPS[p.lamp] || !p.vertices) continue;
    const places = new Int16Array(buffer, from + p.pos, p.vertices * 4), sum = [0, 0, 0];
    for (let k = 0; k < p.vertices; k++) for (let a = 0; a < 3; a++) sum[a] += places[k * 4 + a];
    lamps[p.lamp] = sum.map((s) => s / p.vertices * info.unit);
  }
  return { scale: info.unit, length: info.length, width: info.width, height: info.height, skin, glow: skin ? info.glow : null, lamps,
    body: joined(buffer, from, skin ? info.parts.filter((p) => !p.lamp) : info.parts), over: skin ? joined(buffer, from, info.parts.filter((p) => p.lamp)) : null };
}
