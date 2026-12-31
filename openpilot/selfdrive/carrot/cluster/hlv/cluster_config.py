"""What the HLV modules ask of cluster_config: ours, and the name their layout has in Hyuk's numbering. Not a copied file."""
try:
  from cluster_config import *  # noqa: F403
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster.cluster_config import *  # noqa: F403

CLUSTER_DISPLAY_MODE_LAYOUT3 = 3
