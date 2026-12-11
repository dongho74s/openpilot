"""Tailscale-aware ICE helpers for Carrot Vision WebRTC.

Why this exists
---------------
Carrot Vision uses host-only ICE (no STUN, see webrtcd.StreamSession).
aiortc/aioice gathers host candidates from kernel network interfaces
(``ifaddr.get_adapters()``). When ``tailscaled`` runs with
``--tun=userspace-networking`` (as on the C4), the kernel has no interface
carrying the node's Tailscale IPv4 (100.64.0.0/10), so the answer SDP
contains host candidates only for the hotspot (192.168.43.1) and the
cellular interface -- neither reachable from a remote browser on the
tailnet. The live video therefore connects over the hotspot but never
over Tailscale.

What this module does (userspace mode only)
--------------------------------------------
1. Detect the node's Tailscale IPv4 (``tailscale ip -4``), and check
   whether it is already visible to ``ifaddr`` (kernel TUN mode). If it
   is visible, aioice already gathers it and nothing needs to change.
2. Otherwise, make aioice also bind a UDP socket on 127.0.0.1
   (``tailscaled`` forwards incoming tailnet UDP to the same port on
   localhost), and rewrite the 127.0.0.1 host candidate in the answer
   SDP to the Tailscale IPv4, keeping the same port. The browser then
   sends its STUN checks to the Tailscale address and tailscaled
   delivers them to the localhost ICE socket.

In kernel TUN mode every helper here is a no-op, so hotspot behaviour
is untouched. When no Tailscale IP can be found, everything is a
no-op as well.

This module uses only the standard library so its pure helpers can be
tested without aiortc installed.
"""

import ipaddress
import os
import shutil
import subprocess
import time

_TAILSCALE_CGNAT = ipaddress.IPv4Network("100.64.0.0/10")
_TAILSCALE_BIN_CANDIDATES = (
  "/data/tailscale_1.96.4_arm64/tailscale",
  "/usr/local/bin/tailscale",
  "/usr/bin/tailscale",
)
_CLI_TIMEOUT_S = 5.0
_CACHE_TTL_S = 60.0

_tailscale_ipv4_cache: tuple[float, str | None] | None = None
_localhost_ice_patched = False


def is_tailscale_ipv4(addr: str) -> bool:
  """True if addr is an IPv4 address in Tailscale's CGNAT range."""
  try:
    return ipaddress.IPv4Address(addr) in _TAILSCALE_CGNAT
  except ValueError:
    return False


def _tailscale_ipv4_from_ifaddr() -> str | None:
  """Tailscale IPv4 visible on a kernel interface, if any (kernel TUN mode)."""
  try:
    import ifaddr
  except ImportError:
    return None
  for adapter in ifaddr.get_adapters():
    for ip in adapter.ips:
      if isinstance(ip.ip, str) and is_tailscale_ipv4(ip.ip):
        return ip.ip
  return None


def _find_tailscale_binary() -> str | None:
  if os.environ.get("TAILSCALE_BIN"):
    return os.environ["TAILSCALE_BIN"]
  found = shutil.which("tailscale")
  if found:
    return found
  for candidate in _TAILSCALE_BIN_CANDIDATES:
    if os.path.isfile(candidate) and os.access(candidate, os.X_OK):
      return candidate
  return None


def _tailscale_ipv4_from_cli() -> str | None:
  """Tailscale IPv4 reported by `tailscale ip -4`, if tailscaled runs."""
  binary = _find_tailscale_binary()
  if binary is None:
    return None
  try:
    result = subprocess.run(
      [binary, "ip", "-4"], capture_output=True, text=True, timeout=_CLI_TIMEOUT_S
    )
  except (OSError, subprocess.SubprocessError):
    return None
  if result.returncode != 0:
    return None
  for line in result.stdout.splitlines():
    addr = line.strip()
    if is_tailscale_ipv4(addr):
      return addr
  return None


def get_tailscale_ipv4() -> str | None:
  """The node's Tailscale IPv4, or None when Tailscale is not running."""
  global _tailscale_ipv4_cache
  now = time.monotonic()
  if _tailscale_ipv4_cache is not None and now - _tailscale_ipv4_cache[0] < _CACHE_TTL_S:
    return _tailscale_ipv4_cache[1]
  ip = _tailscale_ipv4_from_ifaddr() or _tailscale_ipv4_from_cli()
  _tailscale_ipv4_cache = (now, ip)
  return ip


def tailscale_needs_ice_workaround() -> str | None:
  """Tailscale IPv4 that aioice cannot gather on its own, or None.

  Returns the Tailscale IPv4 only when it exists AND no kernel
  interface carries it (userspace-networking mode). In kernel TUN
  mode, or without Tailscale, returns None and the caller must not
  change anything.
  """
  ip = get_tailscale_ipv4()
  if ip is None:
    return None
  if _tailscale_ipv4_from_ifaddr() == ip:
    return None
  return ip


def install_localhost_ice_gathering() -> bool:
  """Make aioice also bind a localhost ICE socket. Idempotent.

  aioice gathers host candidates only from kernel interfaces and
  explicitly skips 127.0.0.1. In userspace-networking mode tailscaled
  forwards incoming tailnet UDP to the same port on localhost, so a
  localhost-bound ICE socket is the one that can receive the browser's
  STUN checks. Returns True when the patch is (now) active.
  """
  global _localhost_ice_patched
  if _localhost_ice_patched:
    return True
  try:
    import aioice.ice as _aioice_ice
  except ImportError:
    return False
  original = _aioice_ice.get_host_addresses

  def _get_host_addresses_with_localhost(use_ipv4: bool, use_ipv6: bool) -> list[str]:
    addresses = original(use_ipv4, use_ipv6)
    if use_ipv4 and "127.0.0.1" not in addresses:
      addresses.append("127.0.0.1")
    return addresses

  _aioice_ice.get_host_addresses = _get_host_addresses_with_localhost
  _localhost_ice_patched = True
  return True


def rewrite_answer_sdp_for_tailscale(sdp: str, tailscale_ip: str) -> tuple[str, int]:
  """Rewrite 127.0.0.1 host candidates in an answer SDP to tailscale_ip.

  Only ``a=candidate:`` lines whose host field is 127.0.0.1 and whose
  type is ``host`` are rewritten, keeping foundation, component,
  transport, priority and port. The ``c=`` line and all other
  candidates (hotspot, cellular) are left untouched, so LAN behaviour
  does not change. Returns (new_sdp, number_of_rewritten_candidates).
  """
  if not is_tailscale_ipv4(tailscale_ip):
    return sdp, 0
  rewritten = 0
  out_lines = []
  for line in sdp.splitlines():
    if line.startswith("a=candidate:"):
      fields = line.split(" ")
      # a=candidate:<foundation> <component> <transport> <priority> <host> <port> typ host ...
      if len(fields) >= 8 and fields[4] == "127.0.0.1" and fields[7] == "host":
        fields[4] = tailscale_ip
        line = " ".join(fields)
        rewritten += 1
    out_lines.append(line)
  if rewritten == 0:
    return sdp, 0
  return "\r\n".join(out_lines) + "\r\n", rewritten
