// HLV mode in one file, its 3D road (three.js) included, for the ChevyCar app's road view: leehyuk1108/carrotpilot's drawing
// (traverse_hlv/, tools/sync_hlv.py) with the cars the comma's own cameras see (traverse_hlv_comma/).
import "../features/drive/contents/traverse_hlv_comma/adapter.js";
import { Road3d } from "../features/drive/contents/traverse_hlv/ffsd_road3d.js";
import { createFfsdView } from "../features/drive/contents/traverse_hlv/ffsd_view.js";

globalThis.CarrotTraverseHlv = Object.freeze({
  version: 1,
  createView: (options = {}) => createFfsdView({ createRoad: (road) => new Road3d(road), ...options }),
});
