"""Pick a few CAN frames out of drained raw `can` events without touching every frame through pycapnp.

The in-car HUD does not subscribe to `can`: ~5,000 frames/s through pycapnp is too much for it. This reads the
events' capnp bytes directly, the way the carrot web's live-view stream does (server/features/viz_can.py
pack_raw_fast, measured there at about 1 % of one comma core at 100 ms batches): bus and address of every frame with a
few numpy calls per batch, the data only for the wanted frames. Any layout it does not expect falls back to pycapnp.
(viz_can itself is not imported: its package pulls in the whole web server.)
"""
from __future__ import annotations

import struct
from typing import Any, Iterable

import numpy as np

_Q = struct.Struct("<Q")
_LANE8 = np.arange(8)


def _s30(v: int) -> int:
  return v - (1 << 30) if v & (1 << 29) else v


def _can_list(raw: bytes) -> tuple[int, int, int] | None:
  """Single-segment `can` Event whose List(CanData) has 1 data + 1 pointer word per element
  -> (logMonoTime, first element word, count), else None."""
  if len(raw) < 24 or len(raw) % 8 or raw[0:4] != b"\0\0\0\0":
    return None
  nwords = (len(raw) - 8) // 8
  if int.from_bytes(raw[4:8], "little") != nwords:
    return None
  root = _Q.unpack_from(raw, 8)[0]
  if root & 3 != 0:
    return None
  ev = 1 + _s30((root & 0xFFFFFFFF) >> 2)
  ev_dw = (root >> 32) & 0xFFFF
  pi = ev + ev_dw                                   # union payload (List(CanData)) is pointer slot 0
  if ev_dw < 1 or pi >= nwords:
    return None
  log_mono = _Q.unpack_from(raw, 8 + 8 * ev)[0]
  lp = _Q.unpack_from(raw, 8 + 8 * pi)[0]
  if lp == 0:
    return log_mono, 0, 0
  if lp & 3 != 1 or ((lp >> 32) & 7) != 7:          # list of inline composite structs
    return None
  tag_i = pi + 1 + _s30((lp & 0xFFFFFFFF) >> 2)
  if not 0 <= tag_i < nwords:
    return None
  tag = _Q.unpack_from(raw, 8 + 8 * tag_i)[0]
  count = _s30((tag & 0xFFFFFFFF) >> 2)
  if count < 0 or (tag >> 32) != 0x0001_0001 or tag_i + 1 + 2 * count > nwords:
    return None
  return log_mono, tag_i + 1, count


class RawCanPicker:
  """pick(raws) -> [(bus, address, logMonoTime, data)] of the wanted frames, in order."""

  def __init__(self, wanted: dict[int, Iterable[int]]) -> None:
    self.wanted = {bus: frozenset(addrs) for bus, addrs in wanted.items()}
    self.lut = np.zeros(4 * 2048, dtype=bool)        # (bus << 11 | 11-bit address) -> wanted
    for bus, addrs in self.wanted.items():
      self.lut[[(bus << 11) | a for a in addrs]] = True
    self._fields: tuple[Any, Any, Any] | None = None

  def pick(self, raws: list[bytes], log_module: Any = None) -> list[tuple[int, int, int, bytes]]:
    out = self.pick_fast(raws)
    return out if out is not None else self.pick_capnp(raws, log_module)

  def pick_capnp(self, raws: Iterable[bytes], log_module: Any) -> list[tuple[int, int, int, bytes]]:
    out = []
    for raw in raws:
      with log_module.Event.from_bytes(raw) as event:
        frames = event.can
        if len(frames) and self._fields is None:
          fields = frames[0].schema.fields
          self._fields = (fields["address"], fields["dat"], fields["src"])
        if not len(frames):
          continue
        addr_f, dat_f, src_f = self._fields
        for frame in frames:
          address = frame._get_by_field(addr_f)
          src = frame._get_by_field(src_f)
          if address in self.wanted.get(src, ()):
            out.append((src, address, event.logMonoTime, bytes(frame._get_by_field(dat_f))))
    return out

  def pick_fast(self, raws: list[bytes]) -> list[tuple[int, int, int, bytes]] | None:
    """None means an unexpected layout: use pick_capnp for this batch."""
    starts, counts, monos = [], [], []
    base = 0
    for raw in raws:
      head = _can_list(raw)
      if head is None:
        return None
      log_mono, first, count = head
      if count:
        starts.append(base + 1 + first)             # +1: the segment-table word in front of each message
        counts.append(count)
        monos.append(log_mono)
      base += len(raw) // 8
    if not counts:
      return []
    joined = b"".join(raws)
    words = np.frombuffer(joined, dtype="<u8")
    blk = np.concatenate([words[st:st + 2 * c] for st, c in zip(starts, counts, strict=True)])
    w16 = blk.view("<u2").reshape(-1, 8)            # per frame: addr lo/hi, busTime, src | dat pointer (4 x u16)
    addr, src = w16[:, 0], w16[:, 3] & 0xFF
    hit = (w16[:, 1] == 0) & (addr < 2048) & (src < 4)
    hit[hit] = self.lut[(src[hit] << 11) | addr[hit]]
    hits = np.flatnonzero(hit)
    if len(hits) == 0:
      return []
    cum = np.cumsum(counts)
    msg = np.searchsorted(cum, hits, side="right")
    local = hits - (cum - counts)[msg]
    dp_i = np.asarray(starts)[msg] + 2 * local + 1   # absolute word index of each hit's dat pointer
    dp = blk[2 * hits + 1]
    null = dp == 0
    if not np.all(null | (((dp & np.uint64(3)) == 1) & (((dp >> np.uint64(32)) & np.uint64(7)) == 2))):
      return None
    off = ((dp & np.uint64(0xFFFFFFFF)) >> np.uint64(2)).astype(np.int64)
    off -= (off >= (1 << 29)) * (1 << 30)
    n = np.where(null, 0, (dp >> np.uint64(35)).astype(np.int64))
    start = (dp_i + 1 + off) * 8
    if np.any(~null & ((start < 0) | (start + n > len(joined)))):
      return None
    return [(int(src[h]), int(addr[h]), int(monos[m]), joined[s:s + k])
            for h, m, s, k in zip(hits.tolist(), msg.tolist(), start.tolist(), n.tolist(), strict=True)]
