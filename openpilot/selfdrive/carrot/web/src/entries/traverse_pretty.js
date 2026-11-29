// Pretty mode renderer (Canvas 2D: the external HUD's layout 2), loaded on demand by the drive tab's traverse_live content.
import { createPrettyView } from "../features/drive/contents/traverse_live/pretty_view.js";

globalThis.CarrotTraversePretty = Object.freeze({ version: 1, createView: createPrettyView });
