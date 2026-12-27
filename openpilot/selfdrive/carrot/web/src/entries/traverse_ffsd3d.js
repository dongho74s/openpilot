// FFSD mode's 3D road (three.js), loaded with that mode only by the drive tab's traverse_live content. Without it, or without WebGL,
// FFSD mode draws the same road flat (js/generated/traverse-pretty.js).
import { Road3d } from "../features/drive/contents/traverse_live/ffsd_road3d.js";

globalThis.CarrotTraverseFfsd3d = Object.freeze({ version: 1, createRoad: (options) => new Road3d(options) });
