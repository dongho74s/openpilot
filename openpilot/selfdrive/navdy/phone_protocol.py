"""Navdy phone-link framing, as spoken by the phone's Wayon Navdy Bridge (com.wayon.navdybridge).

Each frame is 0x0D, a little-endian uint32 body size and a protobuf NavdyEvent body: field 2 is the message type and the
payload sits in one extension field (126 for a NotificationEvent). Only the few fields the bridge writes are read.
"""
from __future__ import annotations

from dataclasses import dataclass
import struct

MARKER = 0x0D
# The phone's own reader accepts up to 1 MiB; a guidance payload is at most 16 KiB and a model route chunk well under
# 140 KB, so 256 KiB bounds a frame with room to spare.
MAX_BODY = 262144

TYPE_NOTIFICATION = 26
TYPE_DEVICE_INFO = 27
TYPE_DATE_TIME = 35
TYPE_PING = 40
TYPE_MUSIC_REQUEST = 43
TYPE_MUSIC = 44
EXTENSION_NOTIFICATION = 126


class ProtocolError(ValueError):
  pass


def _varint(data: bytes, offset: int) -> tuple[int, int]:
  value = shift = 0
  while True:
    if offset >= len(data):
      raise ProtocolError('truncated varint')
    byte = data[offset]
    offset += 1
    if shift == 63 and byte & 0xFE:
      raise ProtocolError('varint overflow')
    value |= (byte & 0x7F) << shift
    if not byte & 0x80:
      return value, offset
    shift += 7
    if shift > 63:
      raise ProtocolError('varint overflow')


def fields(data: bytes) -> list[tuple[int, int, int | bytes]]:
  """(field, wire type, value) for every field of one protobuf message; fixed-width values are skipped as bytes."""
  out = []
  offset = 0
  while offset < len(data):
    tag, offset = _varint(data, offset)
    field, wire = tag >> 3, tag & 7
    if field == 0:
      raise ProtocolError('field 0')
    if wire == 0:
      value, offset = _varint(data, offset)
    elif wire == 1 or wire == 5:
      size = 8 if wire == 1 else 4
      if offset + size > len(data):
        raise ProtocolError('truncated fixed field')
      value, offset = data[offset:offset + size], offset + size
    elif wire == 2:
      size, offset = _varint(data, offset)
      if size > len(data) - offset:
        raise ProtocolError('truncated bytes field')
      value, offset = data[offset:offset + size], offset + size
    else:
      raise ProtocolError(f'unsupported wire type {wire}')
    out.append((field, wire, value))
  return out


def _write_varint(out: bytearray, value: int):
  if value < 0:
    value &= (1 << 64) - 1
  while value & ~0x7F:
    out.append((value & 0x7F) | 0x80)
    value >>= 7
  out.append(value)


def _write_varint_field(out: bytearray, field: int, value: int):
  _write_varint(out, field << 3)
  _write_varint(out, value)


def _write_bytes_field(out: bytearray, field: int, value: bytes):
  _write_varint(out, (field << 3) | 2)
  _write_varint(out, len(value))
  out.extend(value)


def encode_event(message_type: int, extension_field: int, payload: bytes) -> bytes:
  body = bytearray()
  _write_varint_field(body, 2, message_type)
  _write_bytes_field(body, extension_field, payload)
  return bytes([MARKER]) + struct.pack('<I', len(body)) + bytes(body)


def encode_notification(notification_id: int, title: str, message: str, app_id: str, source_id: str) -> bytes:
  """A NotificationEvent frame shaped like the HUD-side ones the phone bridge parses (NavdyEventReader)."""
  body = bytearray()
  _write_varint_field(body, 1, notification_id)
  _write_varint_field(body, 2, 0)
  for field, text in ((3, title), (5, message), (6, app_id), (11, source_id)):
    if text:
      _write_bytes_field(body, field, text.encode('utf-8'))
  return encode_event(TYPE_NOTIFICATION, EXTENSION_NOTIFICATION, bytes(body))


@dataclass(frozen=True)
class Notification:
  """Text fields are None when the frame leaves them out (Wire's null), '' only when it sends an empty string."""
  id: int | None
  title: str | None
  subtitle: str | None
  message: str | None
  app_id: str | None
  source_id: str | None
  app_name: str | None = None


@dataclass(frozen=True)
class Event:
  type: int | None
  extensions: dict          # extension field -> payload bytes (the last one wins, like protobuf)
  notifications: int        # how many NotificationEvent extensions the frame carried
  size: int

  def notification(self) -> Notification | None:
    if self.type != TYPE_NOTIFICATION or self.notifications != 1:
      return None
    return parse_notification(self.extensions[EXTENSION_NOTIFICATION])


def _text(value) -> str:
  if not isinstance(value, bytes):
    raise ProtocolError('text field is not length-delimited')
  try:
    return value.decode('utf-8')
  except UnicodeDecodeError as error:
    raise ProtocolError('invalid UTF-8') from error


def parse_notification(payload: bytes) -> Notification:
  values = {}
  for field, _wire, value in fields(payload):
    values[field] = value
  ident = values.get(1)
  return Notification(ident if isinstance(ident, int) else None,
                      *(_text(values[k]) if k in values else None for k in (3, 4, 5, 6, 11, 13)))


def parse_event(body: bytes) -> Event:
  message_type = None
  types = 0
  extensions = {}
  notifications = 0
  for field, wire, value in fields(body):
    if field == 2 and wire == 0:
      types += 1
      message_type = value
    elif wire == 2:
      extensions[field] = value
      if field == EXTENSION_NOTIFICATION:
        notifications += 1
  if types != 1:
    raise ProtocolError('ambiguous event type')
  return Event(message_type, extensions, notifications, len(body))


class FrameReader:
  """Splits a byte stream into frame bodies. A bad marker or size is a broken stream: the caller drops the link."""
  def __init__(self, max_body: int = MAX_BODY):
    self.buffer = bytearray()
    self.max_body = max_body

  def feed(self, data: bytes) -> list[bytes]:
    self.buffer.extend(data)
    bodies = []
    while len(self.buffer) >= 5:
      if self.buffer[0] != MARKER:
        raise ProtocolError('invalid frame marker')
      size = struct.unpack_from('<I', self.buffer, 1)[0]
      if not 0 < size <= self.max_body:
        raise ProtocolError('invalid frame size')
      if len(self.buffer) < 5 + size:
        break
      bodies.append(bytes(self.buffer[5:5 + size]))
      del self.buffer[:5 + size]
    return bodies
