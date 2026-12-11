"""Tests for openpilot.system.webrtc.tailscale_ice.

Stdlib-only so they run without aiortc installed. The aioice
monkey-patch itself is exercised on-device (see the SDP probe in the
fix report); here we cover the pure helpers and the patch wrapper
with a stubbed aioice module.
"""

import sys
import types

import pytest

from openpilot.system.webrtc import tailscale_ice


SAMPLE_ANSWER_SDP = (
  "v=0\r\n"
  "o=- 1 2 IN IP4 127.0.0.1\r\n"
  "s=-\r\n"
  "t=0 0\r\n"
  "a=group:BUNDLE 0 1\r\n"
  "m=video 9 UDP/TLS/RTP/SAVPF 96\r\n"
  "c=IN IP4 192.168.43.1\r\n"
  "a=candidate:aaa 1 udp 2130706431 192.168.43.1 37754 typ host\r\n"
  "a=candidate:bbb 1 udp 2130706431 10.241.59.171 38433 typ host\r\n"
  "a=candidate:ccc 1 udp 2130706431 127.0.0.1 39001 typ host\r\n"
  "a=end-of-candidates\r\n"
)


def test_is_tailscale_ipv4():
  assert tailscale_ice.is_tailscale_ipv4("100.76.139.36")
  assert tailscale_ice.is_tailscale_ipv4("100.64.0.1")
  assert tailscale_ice.is_tailscale_ipv4("100.127.255.255")
  assert not tailscale_ice.is_tailscale_ipv4("192.168.43.1")
  assert not tailscale_ice.is_tailscale_ipv4("10.241.59.171")
  assert not tailscale_ice.is_tailscale_ipv4("127.0.0.1")
  assert not tailscale_ice.is_tailscale_ipv4("not-an-ip")
  assert not tailscale_ice.is_tailscale_ipv4("100.128.0.1")


def test_rewrite_replaces_localhost_candidate_only():
  new_sdp, count = tailscale_ice.rewrite_answer_sdp_for_tailscale(
    SAMPLE_ANSWER_SDP, "100.76.139.36"
  )
  assert count == 1
  assert "a=candidate:ccc 1 udp 2130706431 100.76.139.36 39001 typ host" in new_sdp
  # hotspot + cellular candidates untouched, c= line untouched
  assert "a=candidate:aaa 1 udp 2130706431 192.168.43.1 37754 typ host" in new_sdp
  assert "a=candidate:bbb 1 udp 2130706431 10.241.59.171 38433 typ host" in new_sdp
  assert "c=IN IP4 192.168.43.1" in new_sdp
  assert "127.0.0.1 39001" not in new_sdp


def test_rewrite_no_localhost_candidate_is_noop():
  sdp = SAMPLE_ANSWER_SDP.replace(
    "a=candidate:ccc 1 udp 2130706431 127.0.0.1 39001 typ host\r\n", ""
  )
  new_sdp, count = tailscale_ice.rewrite_answer_sdp_for_tailscale(sdp, "100.76.139.36")
  assert count == 0
  assert new_sdp == sdp


def test_rewrite_ignores_non_host_and_non_tailscale():
  new_sdp, count = tailscale_ice.rewrite_answer_sdp_for_tailscale(
    SAMPLE_ANSWER_SDP, "192.168.1.1"
  )
  assert count == 0
  assert new_sdp == SAMPLE_ANSWER_SDP


def test_rewrite_does_not_touch_srflx_lines():
  sdp = SAMPLE_ANSWER_SDP + (
    "a=candidate:ddd 1 udp 1685987071 203.0.113.7 50000 typ srflx raddr 127.0.0.1 rport 39001\r\n"
  )
  new_sdp, count = tailscale_ice.rewrite_answer_sdp_for_tailscale(sdp, "100.76.139.36")
  assert count == 1
  assert "203.0.113.7 50000 typ srflx raddr 127.0.0.1 rport 39001" in new_sdp


def test_get_tailscale_ipv4_without_binary_returns_none(monkeypatch):
  monkeypatch.setattr(tailscale_ice, "_tailscale_ipv4_cache", None)
  monkeypatch.setattr(tailscale_ice, "_find_tailscale_binary", lambda: None)
  monkeypatch.setattr(tailscale_ice, "_tailscale_ipv4_from_ifaddr", lambda: None)
  assert tailscale_ice.get_tailscale_ipv4() is None


def test_tailscale_needs_workaround_only_when_hidden(monkeypatch):
  monkeypatch.setattr(tailscale_ice, "_tailscale_ipv4_cache", None)
  # userspace mode: CLI reports an IP, ifaddr does not see it
  monkeypatch.setattr(tailscale_ice, "get_tailscale_ipv4", lambda: "100.76.139.36")
  monkeypatch.setattr(tailscale_ice, "_tailscale_ipv4_from_ifaddr", lambda: None)
  assert tailscale_ice.tailscale_needs_ice_workaround() == "100.76.139.36"
  # kernel TUN mode: ifaddr sees the same IP, no workaround needed
  monkeypatch.setattr(
    tailscale_ice, "_tailscale_ipv4_from_ifaddr", lambda: "100.76.139.36"
  )
  assert tailscale_ice.tailscale_needs_ice_workaround() is None
  # no Tailscale at all
  monkeypatch.setattr(tailscale_ice, "get_tailscale_ipv4", lambda: None)
  assert tailscale_ice.tailscale_needs_ice_workaround() is None


def test_install_localhost_gathering_patches_stubbed_aioice(monkeypatch):
  # stub aioice.ice with a fake get_host_addresses
  stub_ice = types.ModuleType("aioice.ice")
  calls = {}

  def fake_get_host_addresses(use_ipv4, use_ipv6):
    calls["args"] = (use_ipv4, use_ipv6)
    return ["192.168.43.1"]

  stub_ice.get_host_addresses = fake_get_host_addresses
  stub_aioice = types.ModuleType("aioice")
  stub_aioice.ice = stub_ice
  monkeypatch.setitem(sys.modules, "aioice", stub_aioice)
  monkeypatch.setitem(sys.modules, "aioice.ice", stub_ice)
  monkeypatch.setattr(tailscale_ice, "_localhost_ice_patched", False)

  assert tailscale_ice.install_localhost_ice_gathering() is True
  assert stub_ice.get_host_addresses(True, False) == ["192.168.43.1", "127.0.0.1"]
  # second install is idempotent: no duplicate localhost entry
  assert tailscale_ice.install_localhost_ice_gathering() is True
  assert stub_ice.get_host_addresses(True, False) == ["192.168.43.1", "127.0.0.1"]
  # ipv6-only gathering does not add the IPv4 localhost address
  assert stub_ice.get_host_addresses(False, True) == ["192.168.43.1"]


def test_install_localhost_gathering_without_aioice_returns_false(monkeypatch):
  import importlib.abc

  class _BlockAioice(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
      if fullname == "aioice" or fullname.startswith("aioice."):
        raise ImportError("aioice blocked for test")
      return None

  monkeypatch.setattr(tailscale_ice, "_localhost_ice_patched", False)
  monkeypatch.delitem(sys.modules, "aioice", raising=False)
  monkeypatch.delitem(sys.modules, "aioice.ice", raising=False)
  monkeypatch.setattr(sys, "meta_path", [_BlockAioice()] + sys.meta_path)
  assert tailscale_ice.install_localhost_ice_gathering() is False
