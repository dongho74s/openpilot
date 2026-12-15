"""Compact Unicode coverage for both deferred BMFont files and live texture fonts."""


class GlyphCoverage(bytearray):
  def add(self, codepoint: int):
    if not 0 <= codepoint <= 0x10FFFF:
      return
    index = codepoint >> 3
    if index >= len(self):
      self.extend(bytes(index + 1 - len(self)))
    self[index] |= 1 << (codepoint & 7)

  def supports(self, text: str) -> bool:
    size = len(self)
    for char in text:
      if char in "\n\r\t":
        continue
      cp = ord(char)
      if cp >> 3 >= size or not (self[cp >> 3] & (1 << (cp & 7))):
        return False
    return True
