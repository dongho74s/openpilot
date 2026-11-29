"""What a remote access page may see of answers that also serve the local page.

Shared by the remote gate (JSON APIs) and the index page bootstrap, so both trim the same fields.
See docs/carrot_remote_access_20261129.md.
"""
from __future__ import annotations

import re

# Device fields a remote page may read besides catalog settings: what the device page shows. No secrets, no serial.
REMOTE_EXTRA_READ_PARAMS = frozenset({
  "DeviceType", "DongleId", "LanguageSetting", "SoftwareMenu", "IsMetric", "IsOnroad", "IsOffroad",
  "UpdateAvailable", "UpdateFailedCount", "UpdaterAvailableBranches", "UpdaterCurrentDescription",
  "UpdaterFetchAvailable", "UpdaterNewDescription", "UpdaterState", "UpdaterTargetBranch", "LastUpdateTime",
  "GitBranch", "ExperimentalMode", "ExperimentalModeConfirmed", "OpenpilotEnabledToggle", "IsLdwEnabled",
  "DisengageOnAccelerator", "AlwaysOnDM", "RecordFront", "RecordAudio", "AlphaLongitudinalEnabled",
  "LongitudinalManeuverMode", "JoystickDebugMode", "AdbEnabled", "SshEnabled", "CarrotVisionEnabled", "ClusterHud",
  "LongitudinalPersonality",
})

# Web settings that hold upload/map URLs (which may embed credentials), support access or auto update.
_WEB_SETTINGS_PRIVATE = re.compile(r"url|support_|upload|auto_update", re.IGNORECASE)


def is_private_web_setting(key) -> bool:
  return bool(_WEB_SETTINGS_PRIVATE.search(str(key)))


def filter_upload_test_answer(payload: dict) -> dict:
  """The upload test reports the saved upload URL, which may carry credentials; a remote page gets the outcome only."""
  payload = dict(payload)
  payload.pop("url", None)
  return payload


def filter_web_settings(settings):
  if not isinstance(settings, dict):
    return {}
  return {k: v for k, v in settings.items() if not _WEB_SETTINGS_PRIVATE.search(str(k))}


def filter_web_settings_answer(payload: dict) -> dict:
  payload = dict(payload)
  if "settings" in payload:
    payload["settings"] = filter_web_settings(payload.get("settings"))
  return payload


def filter_settings_snapshot(payload: dict) -> dict:
  payload = dict(payload)
  payload["device_network"] = {}
  payload["device_ssh"] = {}
  payload["profiles"] = []
  values = payload.get("device_values")
  payload["device_values"] = (
    {k: v for k, v in values.items() if k in REMOTE_EXTRA_READ_PARAMS} if isinstance(values, dict) else {}
  )
  return payload
