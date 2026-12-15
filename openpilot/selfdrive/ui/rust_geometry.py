"""Match the active NumPy build's interpolation rounding on ARM and desktop."""
import numpy as np

from openpilot.common.visuals import native_visuals

native = native_visuals("ui")
# NumPy may compile slope * delta + value with fused multiply-add. Probe
# a point where the two CPU instructions give different low bits.
FUSED = native is not None and bool(np.interp(0.8, [0., 1.], [1., -2.]) != 1. - 3. * 0.8)
