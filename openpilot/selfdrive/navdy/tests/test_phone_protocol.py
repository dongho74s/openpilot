import struct

import pytest

from openpilot.selfdrive.navdy import phone_protocol as proto


def phone_notification(notification_id, title, subtitle, message, app_id, source_id):
  """Byte for byte what the phone bridge's NavdyFrameCodec.notification writes."""
  body = bytearray()
  proto._write_varint_field(body, 1, notification_id)
  proto._write_varint_field(body, 2, 0)
  for field, text in ((3, title), (4, subtitle), (5, message), (6, app_id), (11, source_id)):
    if text:
      proto._write_bytes_field(body, field, text.encode())
  proto._write_varint_field(body, 12, 1)
  proto._write_bytes_field(body, 13, b'Wayon Navigation')
  return proto.encode_event(26, 126, bytes(body))


def test_round_trip_of_a_phone_guidance_notification():
  frame = phone_notification(47101, 'TMAP Guidance', '', '{"active":true}', 'com.wayon.tmap.guidance',
                             'WAYON_TMAP_GUIDANCE_V1')
  assert frame[0] == 0x0D and struct.unpack('<I', frame[1:5])[0] == len(frame) - 5
  [body] = proto.FrameReader().feed(frame)
  event = proto.parse_event(body)
  assert event.type == 26
  note = event.notification()
  assert (note.id, note.title, note.message, note.app_id, note.source_id) == (
    47101, 'TMAP Guidance', '{"active":true}', 'com.wayon.tmap.guidance', 'WAYON_TMAP_GUIDANCE_V1')


def test_reader_reassembles_split_and_joined_frames():
  a = phone_notification(1, 'a', '', 'x' * 300, 'app', 'SRC')
  b = proto.encode_event(40, 140, b'')
  reader = proto.FrameReader()
  stream = a + b + a
  bodies = []
  for i in range(0, len(stream), 7):
    bodies += reader.feed(stream[i:i + 7])
  assert [proto.parse_event(x).type for x in bodies] == [26, 40, 26]
  assert not reader.buffer


@pytest.mark.parametrize('data', [b'\x0c\x01\x00\x00\x00\x00', b'\x0d\x00\x00\x00\x00',
                                  b'\x0d' + struct.pack('<I', proto.MAX_BODY + 1)])
def test_broken_stream_raises(data):
  with pytest.raises(proto.ProtocolError):
    proto.FrameReader().feed(data)


def test_ambiguous_or_missing_type_is_rejected():
  body = bytearray()
  proto._write_varint_field(body, 2, 26)
  proto._write_varint_field(body, 2, 40)
  with pytest.raises(proto.ProtocolError):
    proto.parse_event(bytes(body))
  with pytest.raises(proto.ProtocolError):
    proto.parse_event(b'')


def test_two_notifications_in_one_event_are_not_a_notification():
  note = bytearray()
  proto._write_bytes_field(note, 11, b'SRC')
  body = bytearray()
  proto._write_varint_field(body, 2, 26)
  proto._write_bytes_field(body, 126, bytes(note))
  proto._write_bytes_field(body, 126, bytes(note))
  assert proto.parse_event(bytes(body)).notification() is None


def test_encode_notification_is_what_the_phone_reader_expects():
  frame = proto.encode_notification(47201, 'Challenge', '{"version":2}', 'com.wayon.model.navigation',
                                    'WAYON_MODEL_NAVIGATION_CHALLENGE_V2')
  [body] = proto.FrameReader().feed(frame)
  # NavdyEventReader takes tag 16 (field 2, varint) as the type and field 126 as the notification.
  assert body[:2] == bytes([16, 26])
  note = proto.parse_event(body).notification()
  assert note.source_id == 'WAYON_MODEL_NAVIGATION_CHALLENGE_V2' and note.message == '{"version":2}'
