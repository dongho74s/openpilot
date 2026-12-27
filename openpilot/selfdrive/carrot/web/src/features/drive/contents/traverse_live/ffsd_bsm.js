// A car in the blind spot, in FFSD mode: the line between our lane and that car's takes the warning's colour beside us. The ground of
// that lane stays as it is. Which lines, where and how strongly, for the 3D road and the flat one alike.
import { smooth } from './pretty_model.js';

export const WARN_FROM_M = -13, WARN_TO_M = 14;
/** How strong the colour is `forward` metres ahead: whole beside our car, gone at both ends. */
export const warnAt = (forward) => smooth(forward, WARN_FROM_M, -6) * (1 - smooth(forward, 1, WARN_TO_M));

/** [{ off, strength }] of one road (SteadyLines) of which w is drawn: metres beside the middle of our lane. bsm: how much of either warning. */
export const warnLines = (bsm, lines, w) => (bsm || []).flatMap((a, i) => (a > 0.01 ? lines.paint(i).map(([off, share]) => ({ off, strength: a * w * share })) : []));
