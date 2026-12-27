// Pretty mode and FFSD mode renderers (Canvas 2D), loaded on demand by the drive tab's traverse_live content. Pretty mode is the
// external HUD's layout 2; FFSD mode (options.mode "ffsd") draws the same road and feeds over the whole screen.
import { createFfsdView } from "../features/drive/contents/traverse_live/ffsd_view.js";
import { createPrettyView } from "../features/drive/contents/traverse_live/pretty_view.js";

globalThis.CarrotTraversePretty = Object.freeze({
  version: 2,
  createView: (options = {}) => (options.mode === "ffsd" ? createFfsdView(options) : createPrettyView(options)),
});
