import json
import os
import stat

import pytest

from openpilot.selfdrive.carrot.server.services.remote_access import LoginLimiter, RemoteStore


class Clock:
  def __init__(self, t=1000.0):
    self.t = t

  def __call__(self):
    return self.t


def test_files_are_private(tmp_path):
  root = tmp_path / "remote"
  store = RemoteStore(str(root))
  store.set_password("correct horse")
  store.save_tunnel_token("tok")
  store.device_secret()
  assert stat.S_IMODE(os.stat(root).st_mode) == 0o700
  for name in ("password.json", "sessions.json", "tunnel_token", "device_secret"):
    assert stat.S_IMODE(os.stat(root / name).st_mode) == 0o600, name


def test_password_hash_and_verify(tmp_path):
  store = RemoteStore(str(tmp_path))
  assert not store.has_password()
  assert not store.verify_password("anything1")
  store.set_password("correct horse")
  assert store.has_password()
  assert store.verify_password("correct horse")
  assert not store.verify_password("correct hors")
  assert not store.verify_password("x" * 500)
  raw = (tmp_path / "password.json").read_text()
  assert "correct horse" not in raw
  assert json.loads(raw)["alg"] == "scrypt"


@pytest.mark.parametrize("bad", ["", "short", "x" * 129, None, 12345678])
def test_password_length_rules(tmp_path, bad):
  with pytest.raises(ValueError):
    RemoteStore(str(tmp_path)).set_password(bad)


def test_sessions_expire_and_are_stored_hashed(tmp_path):
  clock = Clock()
  store = RemoteStore(str(tmp_path), clock=clock)
  token = store.create_session()
  assert store.session_valid(token)
  assert token not in (tmp_path / "sessions.json").read_text()
  assert not store.session_valid(token + "x")
  assert not store.session_valid(None)
  assert not store.session_valid("")
  clock.t += 30 * 24 * 3600 + 1
  assert not store.session_valid(token)


def test_password_change_and_revoke_end_sessions(tmp_path):
  store = RemoteStore(str(tmp_path))
  store.set_password("first password")
  a = store.create_session()
  b = store.create_session()
  store.revoke_session(a)
  assert not store.session_valid(a)
  assert store.session_valid(b)
  store.set_password("second password")
  assert not store.session_valid(b)
  c = store.create_session()
  store.revoke_all_sessions()
  assert not store.session_valid(c)


def test_session_count_is_capped(tmp_path):
  clock = Clock()
  store = RemoteStore(str(tmp_path), clock=clock)
  tokens = []
  for _ in range(25):
    clock.t += 1
    tokens.append(store.create_session())
  assert store.session_count() == 20
  assert not store.session_valid(tokens[0])
  assert store.session_valid(tokens[-1])


def test_device_secret_is_stable_and_tunnel_token_round_trips(tmp_path):
  store = RemoteStore(str(tmp_path))
  s1 = store.device_secret()
  assert len(s1) == 64
  assert RemoteStore(str(tmp_path)).device_secret() == s1
  assert store.tunnel_token() is None
  store.save_tunnel_token("  eyJabc  ")
  assert store.tunnel_token() == "eyJabc"
  with pytest.raises(ValueError):
    store.save_tunnel_token("")


def test_enabled_flag_and_state(tmp_path):
  store = RemoteStore(str(tmp_path))
  assert not store.enabled()
  store.set_enabled(True)
  assert store.enabled()
  store.set_enabled(False)
  assert not store.enabled()
  store.update_state(hostname="x.hyuklee.cc")
  store.update_state(error=None)
  assert store.state() == {"hostname": "x.hyuklee.cc", "error": None}


def test_corrupt_files_fail_closed(tmp_path):
  store = RemoteStore(str(tmp_path))
  (tmp_path / "password.json").write_text("{not json")
  (tmp_path / "sessions.json").write_text("[]")
  assert not store.has_password()
  assert not store.verify_password("whatever1")
  assert not store.session_valid("abc")


def test_limiter_locks_client_then_global():
  clock = Clock(0.0)
  lim = LoginLimiter(clock=clock)
  for _ in range(4):
    lim.failure("a")
  assert lim.retry_after("a") == 0
  lim.failure("a")
  assert lim.retry_after("a") == pytest.approx(300)
  assert lim.retry_after("b") == 0
  clock.t += 301
  assert lim.retry_after("a") == 0

  for i in range(20):
    lim.failure(f"c{i}")
  assert lim.retry_after("fresh") == pytest.approx(600)


def test_limiter_success_clears_client_failures():
  lim = LoginLimiter(clock=Clock(0.0))
  for _ in range(4):
    lim.failure("a")
  lim.success("a")
  lim.failure("a")
  assert lim.retry_after("a") == 0


def test_old_sessions_file_put_back_does_not_revive_sessions(tmp_path):
  store = RemoteStore(str(tmp_path))
  store.set_password("first password")
  token = store.create_session()
  saved = (tmp_path / "sessions.json").read_bytes()
  store.set_password("second password")
  (tmp_path / "sessions.json").write_bytes(saved)
  assert not store.session_valid(token)


def test_session_issue_refused_after_generation_moves(tmp_path):
  store = RemoteStore(str(tmp_path))
  store.set_password("first password")
  gen = store.auth_generation()
  store.revoke_all_sessions()
  assert store.create_session(gen) is None
  assert store.session_count() == 0
  assert store.create_session(store.auth_generation()) is not None


def test_disable_ends_sessions_and_enable_if_respects_the_lock(tmp_path):
  store = RemoteStore(str(tmp_path))
  store.set_password("first password")
  token = store.create_session()
  store.set_enabled(True)
  bumped = []
  store.disable(before=lambda: bumped.append(1))
  assert bumped == [1] and not store.enabled() and not store.session_valid(token)
  assert store.enable_if(lambda: False) is False and not store.enabled()
  assert store.enable_if(lambda: True) is True and store.enabled()


def test_unreadable_generation_fails_closed(tmp_path):
  store = RemoteStore(str(tmp_path))
  store.set_password("first password")
  token = store.create_session()
  (tmp_path / "auth_gen").write_text("garbage")
  assert not store.session_valid(token)
  assert store.create_session() is None
