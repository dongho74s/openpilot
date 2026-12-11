import json
from pathlib import Path

import pytest

from openpilot.selfdrive.carrot import carrot_navi
from openpilot.selfdrive.carrot.server.services import params as params_service


class FakeUnknownKeyName(Exception):
  pass


class StaleParams:
  def __init__(self, root: Path) -> None:
    self.root = root

  def get_type(self, key: str):
    raise FakeUnknownKeyName(key)

  def get(self, key: str):
    raise FakeUnknownKeyName(key)

  def get_int(self, key: str):
    raise FakeUnknownKeyName(key)

  def put(self, key: str, value):
    raise FakeUnknownKeyName(key)

  def put_int(self, key: str, value: int):
    raise FakeUnknownKeyName(key)

  def get_param_path(self, key: str = "") -> str:
    return str(self.root / key) if key else str(self.root)


def int_setting(default: int = 0) -> dict:
  return {"min": 0, "max": 60, "default": default}


def test_unregistered_json_setting_uses_atomic_file_fallback(tmp_path, monkeypatch):
  stale_params = StaleParams(tmp_path)
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "Params", lambda: stale_params)
  monkeypatch.setattr(params_service, "UnknownKeyName", FakeUnknownKeyName)

  params_service.set_param_value("FutureIntSetting", 42, int_setting())

  assert (tmp_path / "FutureIntSetting").read_text(encoding="utf-8") == "42"
  assert params_service._read_param_value(stale_params, "FutureIntSetting", 0) == 42


def test_unregistered_fallback_rejects_names_outside_settings(tmp_path, monkeypatch):
  stale_params = StaleParams(tmp_path)
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "Params", lambda: stale_params)
  monkeypatch.setattr(params_service, "UnknownKeyName", FakeUnknownKeyName)

  with pytest.raises(FakeUnknownKeyName):
    params_service.set_param_value("NotInCarrotSettings", 1)


def test_unregistered_read_fallback_rejects_path_traversal(tmp_path):
  stale_params = StaleParams(tmp_path)
  outside = tmp_path.parent / f"{tmp_path.name}_outside"
  outside.write_text("123", encoding="utf-8")

  try:
    assert params_service._read_param_value(stale_params, f"../{outside.name}", 0) == 0
  finally:
    outside.unlink(missing_ok=True)


def test_unregistered_fallback_does_not_hide_other_write_failures(tmp_path, monkeypatch):
  class BrokenParams(StaleParams):
    def put_int(self, key: str, value: int):
      raise OSError("disk full")

  broken_params = BrokenParams(tmp_path)
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "Params", lambda: broken_params)
  monkeypatch.setattr(params_service, "UnknownKeyName", FakeUnknownKeyName)

  with pytest.raises(OSError, match="disk full"):
    params_service.set_param_value("FutureIntSetting", 1, int_setting())


def test_web_params_cannot_write_internal_driver_monitoring_session_state():
  with pytest.raises(ValueError, match="controlled internally"):
    params_service.set_param_value("DriverMonitoringSessionDisabled", True, {"min": 0, "max": 1, "default": 0})


@pytest.mark.parametrize(
  ("enabled", "is_onroad", "clears_alert"),
  ((False, False, True), (False, True, False), (True, False, False)),
)
def test_driver_monitoring_disable_clears_uncertain_alert_only_offroad(monkeypatch, enabled, is_onroad, clears_alert):
  class FakeParams:
    def __init__(self):
      self.removed = []

    def get_bool(self, key: str) -> bool:
      assert key == "IsOnroad"
      return is_onroad

    def put_bool(self, key: str, value: bool) -> None:
      assert (key, value) == ("DriverMonitoringEnabled", enabled)

    def remove(self, key: str) -> None:
      self.removed.append(key)

  fake_params = FakeParams()
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "Params", lambda: fake_params)
  monkeypatch.setattr(params_service, "ParamKeyType", None)

  params_service.set_param_value(
    "DriverMonitoringEnabled",
    enabled,
    {"min": 0, "max": 1, "default": 1},
  )

  assert fake_params.removed == (["Offroad_DriverMonitoringUncertain"] if clears_alert else [])


def test_failed_driver_monitoring_disable_does_not_clear_uncertain_alert(monkeypatch):
  class BrokenParams:
    removed = []

    def put_bool(self, key: str, value: bool) -> None:
      raise OSError("disk full")

    def remove(self, key: str) -> None:
      self.removed.append(key)

  broken_params = BrokenParams()
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "Params", lambda: broken_params)
  monkeypatch.setattr(params_service, "ParamKeyType", None)

  with pytest.raises(OSError, match="disk full"):
    params_service.set_param_value(
      "DriverMonitoringEnabled",
      False,
      {"min": 0, "max": 1, "default": 1},
    )

  assert broken_params.removed == []


def test_restore_rejects_internal_driver_monitoring_session_state(monkeypatch):
  # The internal-key branch does not need a native Params registry, but the
  # preview API performs its environment check before iterating entries.
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "ParamKeyType", object())
  monkeypatch.setattr(params_service, "Params", object)
  monkeypatch.setattr(params_service, "get_param_values", lambda names, defaults: {})

  preview = params_service.preview_param_restore_values({"DriverMonitoringSessionDisabled": True})
  assert preview["summary"] == {"changed": 0, "same": 0, "skipped": 0, "invalid": 1, "selected": 0}
  assert preview["entries"][0]["reason"] == "controlled internally"
  assert not preview["entries"][0]["apply"]

  restored = params_service.restore_param_values_validated({"DriverMonitoringSessionDisabled": True})
  assert restored["result"] == {"ok_cnt": 0, "fail_cnt": 0, "fails": []}


def test_driver_monitoring_enabled_is_excluded_from_file_and_qr_backups(monkeypatch):
  class FakeParamKeyType:
    BOOL = "bool"
    INT = "int"
    FLOAT = "float"
    TIME = "time"
    STRING = "string"
    JSON = "json"
    BYTES = "bytes"

  class BackupParams:
    def all_keys(self):
      return ["DriverMonitoringEnabled", "DriverMonitoringMode", "CarrotVisionEnabled"]

    def get_type(self, key):
      return FakeParamKeyType.INT if key == "DriverMonitoringMode" else FakeParamKeyType.BOOL

    def get_default_value(self, key):
      return "0" if key == "DriverMonitoringMode" else "1"

    def get(self, key, **_kwargs):
      return {
        "DriverMonitoringEnabled": "0",
        "DriverMonitoringMode": "1",
        "CarrotVisionEnabled": "1",
      }[key]

  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "ParamKeyType", FakeParamKeyType)
  monkeypatch.setattr(params_service, "Params", BackupParams)

  assert params_service.get_all_param_values_for_backup() == {
    "DriverMonitoringMode": "1",
    "CarrotVisionEnabled": "1",
  }
  # Keep the existing QR schema so older QR codes still decode the key and the
  # restore filter can safely ignore its value.
  assert params_service._backup_param_names() == [
    "DriverMonitoringEnabled",
    "DriverMonitoringMode",
    "CarrotVisionEnabled",
  ]

  qr = params_service.build_params_qr_payload({
    "DriverMonitoringEnabled": "0",
    "DriverMonitoringSessionDisabled": "1",
    "DriverMonitoringMode": "1",
    "CarrotVisionEnabled": "1",
  })
  assert qr["count"] == 2
  assert params_service.parse_params_qr_payload(qr["payload"]) == {
    "DriverMonitoringMode": "1",
    "CarrotVisionEnabled": "1",
  }

  # Simulate a QR made before the exclusion policy. The stable schema still
  # decodes the key, but restore refuses to apply it even when selected.
  old_qr = params_service._build_params_qr_payload_v4({
    "DriverMonitoringEnabled": "0",
    "DriverMonitoringMode": "1",
  })
  old_values = params_service.parse_params_qr_payload(old_qr["payload"])
  assert old_values == {
    "DriverMonitoringEnabled": "0",
    "DriverMonitoringMode": "1",
  }
  monkeypatch.setattr(params_service, "get_param_values", lambda names, defaults: {
    "DriverMonitoringEnabled": True,
    "DriverMonitoringMode": 0,
  })
  restored = params_service.restore_param_values_validated(
    old_values,
    selected_keys=["DriverMonitoringEnabled"],
  )
  entries = {entry["key"]: entry for entry in restored["preview"]["entries"]}
  assert entries["DriverMonitoringEnabled"]["reason"] == "excluded from backup restore"
  assert not entries["DriverMonitoringEnabled"]["apply"]
  assert restored["result"] == {"ok_cnt": 0, "fail_cnt": 0, "fails": []}


def test_driver_monitoring_enabled_from_old_backup_is_not_restored(monkeypatch):
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "ParamKeyType", object())
  monkeypatch.setattr(params_service, "Params", object)
  monkeypatch.setattr(params_service, "get_param_values", lambda names, defaults: {})

  preview = params_service.preview_param_restore_values(
    {"DriverMonitoringEnabled": "0"},
    selected_keys=["DriverMonitoringEnabled"],
  )
  assert preview["summary"] == {"changed": 0, "same": 0, "skipped": 1, "invalid": 0, "selected": 0}
  assert preview["entries"][0]["reason"] == "excluded from backup restore"
  assert not preview["entries"][0]["apply"]

  restored = params_service.restore_param_values_from_backup({"DriverMonitoringEnabled": "0"})
  assert restored == {"ok_cnt": 0, "fail_cnt": 0, "fails": []}


def test_reset_defaults_restores_driver_monitoring_enabled_to_on(monkeypatch):
  class FakeParamKeyType:
    BOOL = "bool"
    INT = "int"
    FLOAT = "float"
    TIME = "time"
    STRING = "string"
    JSON = "json"
    BYTES = "bytes"

  class RestoreParams:
    def get_type(self, key):
      assert key == "DriverMonitoringEnabled"
      return FakeParamKeyType.BOOL

    def get_bool(self, key):
      assert key == "DriverMonitoringEnabled"
      return False

  writes = []
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "ParamKeyType", FakeParamKeyType)
  monkeypatch.setattr(params_service, "Params", RestoreParams)
  monkeypatch.setattr(params_service, "_catalog_definitions", dict)
  monkeypatch.setattr(params_service, "get_param_values", lambda names, defaults: {"DriverMonitoringEnabled": False})
  monkeypatch.setattr(params_service, "set_param_value", lambda key, value, definition=None: writes.append((key, value)))

  restored = params_service.restore_param_values_validated(
    {"DriverMonitoringEnabled": "1"},
    source="reset_defaults",
  )

  assert restored["preview"]["summary"] == {
    "changed": 1,
    "same": 0,
    "skipped": 0,
    "invalid": 0,
    "selected": 1,
  }
  assert restored["preview"]["entries"][0]["value"] is True
  assert restored["result"] == {"ok_cnt": 1, "fail_cnt": 0, "fails": []}
  assert writes == [("DriverMonitoringEnabled", True)]


def test_old_params_backup_file_is_filtered_before_download(tmp_path):
  backup_path = tmp_path / "params_backup.json"
  backup_path.write_text(json.dumps({
    "DriverMonitoringEnabled": "0",
    "DriverMonitoringSessionDisabled": "1",
    "DriverMonitoringMode": "1",
  }), encoding="utf-8")
  assert params_service.read_param_backup_values(str(backup_path)) == {"DriverMonitoringMode": "1"}


def test_map_param_reader_reads_map_fps_file_while_native_registry_is_stale(tmp_path):
  stale_params = StaleParams(tmp_path)
  (tmp_path / "ClusterNaviMapFps").write_text("3", encoding="utf-8")

  reader = carrot_navi.ClusterNaviMapParamReader(stale_params)

  assert reader._read_int("ClusterNaviMapFps", 1) == 3


def test_unregistered_fallback_waits_for_the_params_lock(tmp_path, monkeypatch):
  """Codex review 2026-12-11: the file fallback renamed without the native writer's lock, so a save could land inside
  the Navdy bridge's move of the old phone direct setting, which holds that lock across its read and writes."""
  import fcntl
  import os
  import threading
  import time
  (tmp_path / "d").mkdir()
  stale_params = StaleParams(tmp_path / "d")
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "Params", lambda: stale_params)
  monkeypatch.setattr(params_service, "UnknownKeyName", FakeUnknownKeyName)
  lock = os.open(tmp_path / ".lock", os.O_CREAT | os.O_RDONLY, 0o775)
  try:
    fcntl.flock(lock, fcntl.LOCK_EX)
    save = threading.Thread(target=params_service.set_param_value, args=("FutureIntSetting", 42, int_setting()))
    save.start()
    time.sleep(0.2)
    assert not (tmp_path / "d" / "FutureIntSetting").exists(), "the save waits for the lock"
  finally:
    os.close(lock)
  save.join(5)
  assert (tmp_path / "d" / "FutureIntSetting").read_text(encoding="utf-8") == "42"
  assert not [p for p in tmp_path.iterdir() if p.name.startswith(".tmp_value_")]


def test_the_navigation_pair_is_read_under_the_params_lock(tmp_path, monkeypatch):
  """Codex review 2026-12-11: a profile or backup read the input before the Navdy bridge moved (1, 3) to (2, 0) and
  the mode after it, saving (1, 0). The pair is now read again under the lock that move holds."""
  import fcntl
  import os
  import threading
  import time
  (tmp_path / "d").mkdir()
  (tmp_path / "d" / "CarrotNaviSource").write_text("1")
  (tmp_path / "d" / "NavdyConnectionMode").write_text("3")
  stale_params = StaleParams(tmp_path / "d")
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "Params", lambda: stale_params)
  monkeypatch.setattr(params_service, "UnknownKeyName", FakeUnknownKeyName)
  names = ["CarrotNaviSource", "NavdyConnectionMode"]
  assert params_service.get_param_values(names, {}) == {"CarrotNaviSource": 1, "NavdyConnectionMode": 3}
  result = {}
  lock = os.open(tmp_path / ".lock", os.O_CREAT | os.O_RDONLY, 0o775)
  try:
    fcntl.flock(lock, fcntl.LOCK_EX)   # the move holds it: input written, mode not yet
    (tmp_path / "d" / "CarrotNaviSource").write_text("2")
    read = threading.Thread(target=lambda: result.update(params_service.get_param_values(names, {})))
    read.start()
    time.sleep(0.2)
    assert not result, "the pair waits for the move"
    (tmp_path / "d" / "NavdyConnectionMode").write_text("0")
  finally:
    os.close(lock)
  read.join(5)
  assert result == {"CarrotNaviSource": 2, "NavdyConnectionMode": 0}
  assert params_service.get_param_values(["CarrotNaviSource"], {}) == {"CarrotNaviSource": 2}   # one alone: no lock



def _held_lock(root):
  import fcntl
  import os
  fd = os.open(root / ".lock", os.O_CREAT | os.O_RDONLY, 0o775)
  fcntl.flock(fd, fcntl.LOCK_EX)
  return fd


def test_a_restore_writes_the_navigation_pair_together_under_the_params_lock(tmp_path, monkeypatch):
  """Codex review 2026-12-11: a restore wrote the input and the Navdy connection mode one by one, so the Navdy bridge
  could read one restored and the other not. Both are now written under the lock the bridge reads them under."""
  import os
  import threading
  import time
  from openpilot.selfdrive.carrot.server.services import param_changes
  (tmp_path / "d").mkdir()
  (tmp_path / "d" / "CarrotNaviSource").write_text("1")
  (tmp_path / "d" / "NavdyConnectionMode").write_text("2")
  stale_params = StaleParams(tmp_path / "d")
  changes = []
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "ParamKeyType", object())
  monkeypatch.setattr(params_service, "Params", lambda: stale_params)
  monkeypatch.setattr(params_service, "UnknownKeyName", FakeUnknownKeyName)
  monkeypatch.setattr(params_service, "_catalog_definitions", dict)
  monkeypatch.setattr(param_changes, "append_param_change", lambda key, before, after, source: changes.append((key, after)))
  result = {}
  lock = _held_lock(tmp_path)
  try:
    restore = threading.Thread(target=lambda: result.update(params_service.restore_param_values_from_backup(
      {"NavdyConnectionMode": "1", "CarrotNaviSource": 0.0})))
    restore.start()
    time.sleep(0.2)
    assert not result and (tmp_path / "d" / "NavdyConnectionMode").read_text() == "2", "neither is written yet"
  finally:
    os.close(lock)
  restore.join(5)
  assert result["ok_cnt"] == 2 and result["fail_cnt"] == 0
  assert [(tmp_path / "d" / key).read_text() for key in ("CarrotNaviSource", "NavdyConnectionMode")] == ["0", "1"]
  assert sorted(changes) == [("CarrotNaviSource", "0"), ("NavdyConnectionMode", "1")]   # read back as the files hold them
  assert not [p for p in tmp_path.iterdir() if p.name.startswith(".tmp_value_")]
  result = params_service.restore_param_values_from_backup({"CarrotNaviSource": 5, "NavdyConnectionMode": 3})
  assert (result["ok_cnt"], result["fail_cnt"]) == (1, 1) and result["fails"][0]["key"] == "CarrotNaviSource"
  assert (tmp_path / "d" / "NavdyConnectionMode").read_text() == "3"


def test_a_backup_reads_the_navigation_pair_together_under_the_params_lock(tmp_path, monkeypatch):
  import os
  import threading
  import time

  class FakeParamKeyType:
    BOOL, INT, FLOAT, TIME, STRING, JSON, BYTES = "bool", "int", "float", "time", "string", "json", "bytes"

  class BackupParams:
    def all_keys(self):
      return ["CarrotNaviSource", "NavdyConnectionMode"]
    def get_type(self, key):
      return FakeParamKeyType.INT
    def get_default_value(self, key):
      return "0"
    def get(self, key, **_kwargs):
      return (tmp_path / "d" / key).read_text()
    def get_param_path(self, key=""):
      return str(tmp_path / "d" / key) if key else str(tmp_path / "d")

  (tmp_path / "d").mkdir()
  (tmp_path / "d" / "CarrotNaviSource").write_text("1")
  (tmp_path / "d" / "NavdyConnectionMode").write_text("3")
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "ParamKeyType", FakeParamKeyType)
  monkeypatch.setattr(params_service, "Params", BackupParams)
  result = {}
  lock = _held_lock(tmp_path)
  try:
    (tmp_path / "d" / "CarrotNaviSource").write_text("2")   # the move, half written
    backup = threading.Thread(target=lambda: result.update(params_service.get_all_param_values_for_backup()))
    backup.start()
    time.sleep(0.2)
    assert not result, "the pair waits for the move"
    (tmp_path / "d" / "NavdyConnectionMode").write_text("0")
  finally:
    os.close(lock)
  backup.join(5)
  assert result == {"CarrotNaviSource": "2", "NavdyConnectionMode": "0"}



def test_a_failed_second_write_puts_the_first_back(tmp_path, monkeypatch):
  """Codex review 2026-12-11: the input restored and the mode failing left half a pair, (1, 1) from (2, 1)."""
  from openpilot.selfdrive.carrot.server.services import param_changes
  (tmp_path / "d").mkdir()
  (tmp_path / "d" / "CarrotNaviSource").write_text("2")
  (tmp_path / "d" / "NavdyConnectionMode").write_text("1")
  stale_params = StaleParams(tmp_path / "d")
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "ParamKeyType", object())
  monkeypatch.setattr(params_service, "Params", lambda: stale_params)
  monkeypatch.setattr(params_service, "_catalog_definitions", dict)
  monkeypatch.setattr(param_changes, "append_param_change", lambda *args, **kwargs: None)
  write = params_service._write_param_file
  def failing(params, key, raw, **kwargs):
    if key == "NavdyConnectionMode" and raw == "2":
      raise OSError("disk full")
    write(params, key, raw, **kwargs)
  monkeypatch.setattr(params_service, "_write_param_file", failing)
  result = params_service.restore_param_values_from_backup({"CarrotNaviSource": "1", "NavdyConnectionMode": "2"})
  assert (result["ok_cnt"], result["fail_cnt"]) == (0, 2)
  assert [(tmp_path / "d" / key).read_text() for key in ("CarrotNaviSource", "NavdyConnectionMode")] == ["2", "1"]
  (tmp_path / "d" / "CarrotNaviSource").unlink()   # a missing value goes back to missing
  params_service.restore_param_values_from_backup({"CarrotNaviSource": "1", "NavdyConnectionMode": "2"})
  assert not (tmp_path / "d" / "CarrotNaviSource").exists()



@pytest.mark.parametrize("fail_key", ["CarrotNaviSource", "NavdyConnectionMode"])
def test_a_failure_after_the_file_was_replaced_puts_it_back_too(tmp_path, monkeypatch, fail_key):
  """Codex review 2026-12-11: a folder fsync failing after the rename left that key restored and reported failed.
  The original is kept byte for byte, a damaged one too."""
  from openpilot.selfdrive.carrot.server.services import param_changes
  (tmp_path / "d").mkdir()
  (tmp_path / "d" / "CarrotNaviSource").write_bytes(b"\xff\xfe2")
  (tmp_path / "d" / "NavdyConnectionMode").write_text("1")
  stale_params = StaleParams(tmp_path / "d")
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "ParamKeyType", object())
  monkeypatch.setattr(params_service, "Params", lambda: stale_params)
  monkeypatch.setattr(params_service, "_catalog_definitions", dict)
  monkeypatch.setattr(param_changes, "append_param_change", lambda *args, **kwargs: None)
  write = params_service._write_param_file
  def replaced_then_failed(params, key, raw, **kwargs):
    write(params, key, raw, **kwargs)
    if key == fail_key and raw in ("1", "2"):
      raise OSError("fsync of the folder failed")
  monkeypatch.setattr(params_service, "_write_param_file", replaced_then_failed)
  result = params_service.restore_param_values_from_backup({"CarrotNaviSource": "1", "NavdyConnectionMode": "2"})
  assert (result["ok_cnt"], result["fail_cnt"]) == (0, 2)
  assert (tmp_path / "d" / "CarrotNaviSource").read_bytes() == b"\xff\xfe2"
  assert (tmp_path / "d" / "NavdyConnectionMode").read_text() == "1"
  monkeypatch.setattr(params_service, "_write_param_file", write)
  result = params_service.restore_param_values_from_backup({"CarrotNaviSource": "1", "NavdyConnectionMode": "2"})
  assert (result["ok_cnt"], result["fail_cnt"]) == (2, 0), "a valid backup replaces a damaged value"
  assert [(tmp_path / "d" / key).read_text() for key in ("CarrotNaviSource", "NavdyConnectionMode")] == ["1", "2"]



def test_a_put_back_failing_too_says_the_pair_may_be_mixed(tmp_path, monkeypatch):
  """Codex review 2026-12-11: with the storage full the put back fails too; that is said, not hidden."""
  from openpilot.selfdrive.carrot.server.services import param_changes
  (tmp_path / "d").mkdir()
  (tmp_path / "d" / "CarrotNaviSource").write_text("2")
  (tmp_path / "d" / "NavdyConnectionMode").write_text("1")
  stale_params = StaleParams(tmp_path / "d")
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "ParamKeyType", object())
  monkeypatch.setattr(params_service, "Params", lambda: stale_params)
  monkeypatch.setattr(params_service, "_catalog_definitions", dict)
  monkeypatch.setattr(param_changes, "append_param_change", lambda *args, **kwargs: None)
  write = params_service._write_param_file
  calls = []
  def storage_full(params, key, raw, **kwargs):
    calls.append(key)
    if len(calls) == 1:
      return write(params, key, raw, **kwargs)
    raise OSError(28, "No space left on device")
  monkeypatch.setattr(params_service, "_write_param_file", storage_full)
  result = params_service.restore_param_values_from_backup({"CarrotNaviSource": "1", "NavdyConnectionMode": "2"})
  assert (result["ok_cnt"], result["fail_cnt"]) == (0, 2)
  assert all("could not put back CarrotNaviSource" in fail["err"] for fail in result["fails"])



def test_web_reads_a_damaged_number_without_the_native_get_int(monkeypatch):
  """Codex review 2026-12-11: get_int/get_float end the server on a damaged value; params.get casts in Python."""
  class Types:
    INT, FLOAT, BOOL = "int", "float", "bool"
  class NativeLike:
    values = {"CarrotNaviSource": None, "NavdyConnectionMode": 2, "SomeFloat": 1.5}
    def get_type(self, key):
      return Types.FLOAT if key == "SomeFloat" else Types.INT
    def get(self, key):
      return self.values[key]   # the native get gives None for a damaged value
    def get_int(self, key):
      raise AssertionError("native get_int would end the process on a damaged value")
    get_float = get_int
  monkeypatch.setattr(params_service, "ParamKeyType", Types)
  params = NativeLike()
  assert params_service._read_param_value(params, "CarrotNaviSource", None) == 0
  assert params_service._read_param_value(params, "NavdyConnectionMode", None) == 2
  assert params_service._read_param_value(params, "SomeFloat", None) == 1.5



def test_a_valid_backup_replaces_a_damaged_number_even_with_0(tmp_path, monkeypatch):
  """Codex review 2026-12-11: a damaged NavdyConnectionMode read as 0, so restoring 0 was "same" and never written;
  the bridge kept refusing the link."""
  from openpilot.selfdrive.carrot.server.services import param_changes

  class Types:
    INT, FLOAT, BOOL, STRING, JSON, BYTES, TIME = "int", "float", "bool", "string", "json", "bytes", "time"

  class NativeLike(StaleParams):
    def get_type(self, key):
      return Types.INT
    def get(self, key, **_kwargs):   # the native get: None for missing or damaged
      try:
        return int((self.root / key).read_text())
      except (FileNotFoundError, ValueError):
        return None
    def get_int(self, key):
      raise AssertionError("native get_int would end the process on a damaged value")
    def check_key(self, key):
      return key

  (tmp_path / "d").mkdir()
  (tmp_path / "d" / "CarrotNaviSource").write_text("1")
  (tmp_path / "d" / "NavdyConnectionMode").write_text("x")
  params = NativeLike(tmp_path / "d")
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "ParamKeyType", Types)
  monkeypatch.setattr(params_service, "Params", lambda: params)
  monkeypatch.setattr(params_service, "_catalog_definitions", dict)
  monkeypatch.setattr(param_changes, "append_param_change", lambda *args, **kwargs: None)
  assert params_service._read_param_value(params, "NavdyConnectionMode", None) == "x"
  assert params_service._read_param_value(params, "Missing", None) == 0, "missing is still 0"
  for damaged, shown in (("x", "x"), ("1e-1", "1e-1"), ("", "0"), ("  ", "0"), ("0.0", "0.0"), ("00", "00"), ("5", "5"),
                         (" " * 16 + "0", " " * 16 + "0")):   # the bridge reads at most 16 bytes
    (tmp_path / "d" / "NavdyConnectionMode").write_text(damaged)
    assert params_service._read_param_value(params, "NavdyConnectionMode", None) == shown
    result = params_service.restore_param_values_validated({"CarrotNaviSource": 1, "NavdyConnectionMode": 0})
    assert result["result"]["fail_cnt"] == 0, damaged
    assert (tmp_path / "d" / "NavdyConnectionMode").read_text() == "0", f"{damaged!r} must not pass for 0"
  result = params_service.restore_param_values_validated({"CarrotNaviSource": 1, "NavdyConnectionMode": 0})
  assert all(entry["status"] == "same" for entry in result["preview"]["entries"]), "a valid 0 is still same"



@pytest.mark.parametrize("stored,restored,selected,after", [
  (("2", "0"), {"CarrotNaviSource": 1, "NavdyConnectionMode": 3}, None, ("2", "0")),   # already moved: nothing to write
  (("0", "0"), {"CarrotNaviSource": 1, "NavdyConnectionMode": 3}, None, ("2", "0")),
  (("1", "1"), {"NavdyConnectionMode": 3}, None, ("2", "0")),                          # the stored Navdy HUD moves too
  (("1", "1"), {"CarrotNaviSource": 1, "NavdyConnectionMode": 3}, ["NavdyConnectionMode"], ("2", "0")),
  (("0", "1"), {"NavdyConnectionMode": 3}, None, ("0", "0")),                          # network keeps network
  (("0", "1"), {"CarrotNaviSource": 1, "NavdyConnectionMode": 3}, ["CarrotNaviSource"], ("1", "1")),   # mode not restored
  (("0", "0"), {"CarrotNaviSource": 1, "NavdyConnectionMode": 2}, None, ("1", "2")),   # not phone direct: as it is
])
def test_an_old_phone_direct_backup_is_restored_as_bluetooth(tmp_path, monkeypatch, stored, restored, selected, after):
  """Codex review 2026-12-11: restored as (1, 3), the bridge moved it seconds later behind the settings page's cache,
  and choosing Navdy HUD there looked like no change."""
  from openpilot.selfdrive.carrot.server.services import param_changes

  class Types:
    INT, FLOAT, BOOL, STRING, JSON, BYTES, TIME = "int", "float", "bool", "string", "json", "bytes", "time"

  class NativeLike(StaleParams):
    def get_type(self, key):
      return Types.INT
    def get(self, key, **_kwargs):
      try:
        return int((self.root / key).read_text())
      except (FileNotFoundError, ValueError):
        return None
    def check_key(self, key):
      return key

  (tmp_path / "d").mkdir()
  (tmp_path / "d" / "CarrotNaviSource").write_text(stored[0])
  (tmp_path / "d" / "NavdyConnectionMode").write_text(stored[1])
  params = NativeLike(tmp_path / "d")
  monkeypatch.setattr(params_service, "HAS_PARAMS", True)
  monkeypatch.setattr(params_service, "ParamKeyType", Types)
  monkeypatch.setattr(params_service, "Params", lambda: params)
  monkeypatch.setattr(params_service, "_catalog_definitions", dict)
  monkeypatch.setattr(param_changes, "append_param_change", lambda *args, **kwargs: None)
  result = params_service.restore_param_values_validated(restored, selected)
  assert result["result"]["fail_cnt"] == 0
  assert ((tmp_path / "d" / "CarrotNaviSource").read_text(), (tmp_path / "d" / "NavdyConnectionMode").read_text()) == after
  applied = {entry["key"]: entry["value"] for entry in result["preview"]["entries"] if entry.get("apply")}
  assert applied.get("NavdyConnectionMode", 0) != 3, "the page caches the applied values: never the old mode 3"
