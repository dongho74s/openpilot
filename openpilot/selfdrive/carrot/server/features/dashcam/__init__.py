from .bookmark_upload import register as register_bookmarks
from .routes import register as register_dashcam
from .share import register as register_share


def register(app) -> None:
  # Replay is client-computed. The device exposes only the read-only source
  # routes registered by routes.py; legacy scan/query/cache handlers stay off.
  register_dashcam(app)
  register_share(app)
  register_bookmarks(app)

__all__ = ["register"]
