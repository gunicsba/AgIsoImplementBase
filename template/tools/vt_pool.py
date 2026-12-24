"""ISO 11783-6 object pool writer, from gunicsba/AgIsoStripTill (tools/vt_pool.py). Standard library only."""

import pathlib
import struct

ROOT = pathlib.Path(__file__).resolve().parents[1]

# --- Colours ---------------------------------------------------------------------------------
BLACK, WHITE, GREEN, TEAL, MAROON, PURPLE, OLIVE, SILVER = range(8)
GREY, BLUE, LIME, CYAN, RED, MAGENTA, YELLOW, NAVY = range(8, 16)


def rgb(r, g, b):
    """Colour of the 6x6x6 cube in the standard palette, each component 0..5 (0x00, 0x33 .. 0xFF)."""
    return 16 + r * 36 + g * 6 + b


DARK_GREEN = rgb(0, 2, 0)
POTATO = rgb(4, 3, 1)
POTATO_DARK = rgb(3, 2, 0)
PANEL = rgb(5, 5, 5)
BACKGROUND = rgb(4, 4, 4)
LABEL = rgb(1, 1, 1)
ALARM_RED = rgb(4, 0, 0)
KEY_BG = rgb(4, 4, 3)

# --- Font sizes ------------------------------------------------------------------------------
F6x8, F8x8, F8x12, F12x16, F16x16, F16x24, F24x32, F32x32, F32x48, F48x64 = range(10)
LATIN1 = 0  # ISO 8859-1, works on every VT. It has no o/u with double acute, so texts avoid them

# --- Justification (VT 4): horizontal | vertical ---------------------------------------------
LEFT, CENTER, RIGHT = 0, 1, 2
TOP, MIDDLE, BOTTOM = 0, 4, 8

NONE = 0xFFFF


def u8(v):
    return struct.pack("<B", v)


def u16(v):
    return struct.pack("<H", v)


def i16(v):
    return struct.pack("<h", v)


def u32(v):
    return struct.pack("<I", v)


def i32(v):
    return struct.pack("<i", v)


def f32(v):
    return struct.pack("<f", v)


def children(items):
    """List of (object id, x, y)."""
    return b"".join(u16(i) + i16(x) + i16(y) for i, x, y in items)


class Pool:
    def __init__(self):
        self.objects = {}
        self.order = []
        self.references = []
        self.names = {}
        self.fonts = {}
        self.lines = {}
        self.fills = {}
        self.next_auto = 30000

    def add(self, object_id, body, refs=(), name=None):
        if object_id in self.objects:
            raise ValueError(f"duplicate object id {object_id}")
        self.objects[object_id] = u16(object_id) + body
        self.order.append(object_id)
        self.references += [(object_id, r) for r in refs if r != NONE]
        if name:
            self.names[name] = object_id
        return object_id

    def auto(self):
        self.next_auto += 1
        return self.next_auto

    # Attributes are shared: one object per distinct look.
    def font(self, colour, size, style=0):
        key = (colour, size, style)
        if key not in self.fonts:
            self.fonts[key] = self.add(self.auto(), u8(23) + u8(colour) + u8(size) + u8(LATIN1) + u8(style) + u8(0))
        return self.fonts[key]

    def line(self, colour, width=1, art=0xFFFF):
        key = (colour, width, art)
        if key not in self.lines:
            self.lines[key] = self.add(self.auto(), u8(24) + u8(colour) + u8(width) + u16(art) + u8(0))
        return self.lines[key]

    def fill(self, colour):
        if colour not in self.fills:
            self.fills[colour] = self.add(self.auto(), u8(25) + u8(2) + u8(colour) + u16(NONE) + u8(0))
        return self.fills[colour]

    # Output objects ----------------------------------------------------------------------
    def text(self, w, h, text, colour=BLACK, size=F8x12, just=LEFT | MIDDLE, bg=WHITE, transparent=True, object_id=None, name=None, wrap=False):
        data = text.encode("iso-8859-1")
        font = self.font(colour, size)
        return self.add(object_id or self.auto(),
                        u8(11) + u16(w) + u16(h) + u8(bg) + u16(font) + u8((1 if transparent else 0) | (2 if wrap else 0)) + u16(NONE) +
                        u8(just) + u16(len(data)) + data + u8(0), refs=[font], name=name)

    def number(self, object_id, w, h, value, scale, decimals, colour=BLACK, size=F16x24, just=RIGHT | MIDDLE, offset=0, name=None,
               var=NONE):
        font = self.font(colour, size)
        return self.add(object_id, u8(12) + u16(w) + u16(h) + u8(WHITE) + u16(font) + u8(1) + u16(var) + u32(value) +
                        i32(offset) + f32(scale) + u8(decimals) + u8(0) + u8(just) + u8(0), refs=[font, var], name=name)

    def number_variable(self, object_id, value, name=None):
        return self.add(object_id, u8(21) + u32(value), name=name)

    def input_number(self, object_id, w, h, value, minimum, maximum, scale, decimals, size=F16x24, offset=0, name=None):
        font = self.font(BLACK, size)
        return self.add(object_id, u8(9) + u16(w) + u16(h) + u8(WHITE) + u16(font) + u8(0) + u16(NONE) + u32(value) +
                        u32(minimum) + u32(maximum) + i32(offset) + f32(scale) + u8(decimals) + u8(0) + u8(RIGHT | MIDDLE) +
                        u8(1) + u8(0), refs=[font], name=name)

    def input_boolean(self, object_id, size, value, name=None):
        font = self.font(BLACK, F16x24)
        return self.add(object_id, u8(7) + u8(WHITE) + u16(size) + u16(font) + u16(NONE) + u8(value) + u8(1) + u8(0),
                        refs=[font], name=name)

    def input_list(self, object_id, w, h, value, items, name=None):
        return self.add(object_id, u8(10) + u16(w) + u16(h) + u16(NONE) + u8(value) + u8(len(items)) + u8(1) + u8(0) +
                        b"".join(u16(i) for i in items), refs=items, name=name)

    def rect(self, w, h, fill_colour, line_colour=None, line_width=1, object_id=None, name=None):
        line = self.line(line_colour if line_colour is not None else fill_colour, line_width)
        fill = self.fill(fill_colour)
        return self.add(object_id or self.auto(), u8(14) + u16(line) + u16(w) + u16(h) + u8(0) + u16(fill) + u8(0),
                        refs=[line, fill], name=name)

    def hline(self, w, colour, width=1):
        line = self.line(colour, width)
        return self.add(self.auto(), u8(13) + u16(line) + u16(w) + u16(1) + u8(0) + u8(0), refs=[line])

    def ellipse(self, w, h, fill_colour, line_colour, line_width=1, object_id=None, name=None):
        line = self.line(line_colour, line_width)
        fill = self.fill(fill_colour)
        return self.add(object_id or self.auto(), u8(15) + u16(line) + u16(w) + u16(h) + u8(0) + u8(0) + u8(0) + u16(fill) + u8(0),
                        refs=[line, fill], name=name)

    def polygon(self, w, h, points, fill_colour, line_colour, line_width=1):
        line = self.line(line_colour, line_width)
        fill = self.fill(fill_colour)
        body = (u8(16) + u16(w) + u16(h) + u16(line) + u16(fill) + u8(0) + u8(len(points)) + u8(0) +
                b"".join(u16(x) + u16(y) for x, y in points))
        return self.add(self.auto(), body, refs=[line, fill])

    def bar(self, object_id, w, h, value, colour, ticks=0, target=None, name=None, maximum=100, var=NONE):
        options = 0x01 | 0x10 | 0x20  # border, horizontal, grows to the right
        if target is not None:
            options |= 0x02
        if ticks:
            options |= 0x04
        return self.add(object_id, u8(18) + u16(w) + u16(h) + u8(colour) + u8(BLACK) + u8(options) + u8(ticks) +
                        u16(0) + u16(maximum) + u16(var) + u16(value) + u16(NONE) + u16(target or 0) + u8(0),
                        refs=[var], name=name)

    def container(self, w, h, items):
        return self.add(self.auto(), u8(3) + u16(w) + u16(h) + u8(0) + u8(len(items)) + u8(0) + children(items),
                        refs=[i for i, _, _ in items])

    # Masks -------------------------------------------------------------------------------
    def data_mask(self, object_id, soft_key_mask, items, bg=BACKGROUND, name=None):
        return self.add(object_id, u8(1) + u8(bg) + u16(soft_key_mask) + u8(len(items)) + u8(0) + children(items),
                        refs=[soft_key_mask] + [i for i, _, _ in items], name=name)

    def alarm_mask(self, object_id, soft_key_mask, items, priority=0, acoustic=0, bg=ALARM_RED, name=None):
        return self.add(object_id, u8(2) + u8(bg) + u16(soft_key_mask) + u8(priority) + u8(acoustic) + u8(len(items)) + u8(0) +
                        children(items), refs=[soft_key_mask] + [i for i, _, _ in items], name=name)

    def soft_key_mask(self, object_id, keys, name=None):
        return self.add(object_id, u8(4) + u8(BACKGROUND) + u8(len(keys)) + u8(0) + b"".join(u16(k) for k in keys),
                        refs=keys, name=name)

    def key(self, object_id, key_code, items, bg=KEY_BG, name=None):
        return self.add(object_id, u8(5) + u8(bg) + u8(key_code) + u8(len(items)) + u8(0) + children(items),
                        refs=[i for i, _, _ in items], name=name)

    def working_set(self, active_mask, items):
        body = (u8(0) + u8(PANEL) + u8(1) + u16(active_mask) + u8(len(items)) + u8(0) + u8(1) + children(items) + b"en")
        self.add(0, body, refs=[active_mask] + [i for i, _, _ in items])
        self.order.remove(0)
        self.order.insert(0, 0)  # the working set goes first

    def build(self):
        missing = sorted({r for _, r in self.references if r not in self.objects})
        if missing:
            raise ValueError(f"referenced objects missing: {missing}")
        return b"".join(self.objects[i] for i in self.order)
