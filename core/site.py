# -*- coding: utf-8 -*-
"""Where everything is.

The default site is the thesis site: a 100 x 100 m yard with eight gateways on
its edge, and a 30 x 30 m building in the middle divided into sixteen 7.5 m
cells, six gateways on the building's walls and two UWB anchors on the south
wall of every cell. For a real deployment write your own coordinates into a
site.json (Site.save writes a template) and pass it to the server.

Numbering, used by the firmware too:
    gateway radio ids   1..8   yard  (G1..G8)      9..14  building (I1..I6)
    anchor short addr   0x0A00 + cell  (type A, carries LoRa)
                        0x0B00 + cell  (type B, woken over GPIO)
    cells               indoor Z1..Z16, yard Y1..Y100 (thesis numbering:
                        south-west first, east along a row, then north)
"""
import json
import math
from dataclasses import asdict, dataclass, field

# the layouts every thesis radio-map figure used (lora_simulator.auto_layout)
_YARD_GW = [(0, 0), (100, 0), (100, 100), (0, 100),
            (50, 0), (100, 50), (50, 100), (0, 50)]
_BLD_GW = [(0, 0), (30, 0), (30, 30), (0, 30), (15, 0), (15, 30)]


@dataclass
class Gateway:
    id: int
    name: str
    x: float
    y: float
    where: str                      # "yard" or "building"


@dataclass
class Anchor:
    short: int                      # UWB short address
    cell: int
    role: str                       # "A" or "B"
    x: float
    y: float

    @property
    def label(self):
        return "%s%d" % (self.role, self.cell)


@dataclass
class Cell:
    key: str                        # "Z5" or "Y23"
    num: int
    kind: str                       # "indoor" or "yard"
    x0: float
    y0: float
    side: float

    @property
    def cx(self):
        return self.x0 + self.side / 2

    @property
    def cy(self):
        return self.y0 + self.side / 2

    def contains(self, x, y, margin=0.0):
        return (self.x0 - margin <= x <= self.x0 + self.side + margin and
                self.y0 - margin <= y <= self.y0 + self.side + margin)


@dataclass
class Site:
    yard: float = 100.0
    bx0: float = 35.0               # building footprint
    by0: float = 35.0
    bside: float = 30.0
    ncell: int = 4                  # indoor cells per side
    ycell: float = 10.0             # yard cell side
    door: tuple = (46.25, 35.0)     # the middle of Z2's south wall
    anchor_inset: float = 0.4       # anchors sit this far in from the cell corners
    gateways: list = field(default_factory=list)
    anchors: list = field(default_factory=list)

    def __post_init__(self):
        if not self.gateways:
            self.gateways = (
                [Gateway(i + 1, "G%d" % (i + 1), float(x), float(y), "yard")
                 for i, (x, y) in enumerate(_YARD_GW)] +
                [Gateway(9 + i, "I%d" % (i + 1), self.bx0 + x, self.by0 + y, "building")
                 for i, (x, y) in enumerate(_BLD_GW)])
        if not self.anchors:
            s, d = self.cside, self.anchor_inset
            for k in range(1, self.ncell ** 2 + 1):
                r, c = divmod(k - 1, self.ncell)
                x0, y0 = self.bx0 + c * s, self.by0 + r * s
                # both anchors on the cell's south wall: the whole cell then lies
                # on one side of their baseline and the mirror root never does
                self.anchors.append(Anchor(0x0A00 + k, k, "A", x0 + d, y0 + d / 2))
                self.anchors.append(Anchor(0x0B00 + k, k, "B", x0 + s - d, y0 + d / 2))
        self._build_cells()

    # ------------------------------------------------------------ geometry
    @property
    def cside(self):
        return self.bside / self.ncell

    def _build_cells(self):
        self.indoor = [Cell("Z%d" % k, k, "indoor",
                            self.bx0 + ((k - 1) % self.ncell) * self.cside,
                            self.by0 + ((k - 1) // self.ncell) * self.cside, self.cside)
                       for k in range(1, self.ncell ** 2 + 1)]
        n = int(round(self.yard / self.ycell))
        self.yard_all = [Cell("Y%d" % k, k, "yard",
                              ((k - 1) % n) * self.ycell, ((k - 1) // n) * self.ycell,
                              self.ycell)
                         for k in range(1, n * n + 1)]
        # a yard cell whose centre lies on or inside the building cannot be
        # stood in while outdoors; the survey skips it
        self.yard_cells = [c for c in self.yard_all
                           if not self.inside(c.cx, c.cy, strict=False)]
        self.yard_n = n
        self.by_key = {c.key: c for c in self.indoor + self.yard_all}
        self.gw_by_id = {g.id: g for g in self.gateways}
        self.anchor_by_short = {a.short: a for a in self.anchors}

    def inside(self, x, y, strict=True):
        b0x, b0y, b1x, b1y = self.bx0, self.by0, self.bx0 + self.bside, self.by0 + self.bside
        if strict:
            return b0x < x < b1x and b0y < y < b1y
        return b0x <= x <= b1x and b0y <= y <= b1y

    def envelope_depth(self, x, y):
        """Signed distance to the building envelope: positive inside."""
        dx = min(x - self.bx0, self.bx0 + self.bside - x)
        dy = min(y - self.by0, self.by0 + self.bside - y)
        if dx >= 0 and dy >= 0:
            return min(dx, dy)
        ox = max(self.bx0 - x, 0.0, x - self.bx0 - self.bside)
        oy = max(self.by0 - y, 0.0, y - self.by0 - self.bside)
        return -math.hypot(ox, oy)

    def indoor_cell_at(self, x, y):
        if not self.inside(x, y, strict=False):
            return None
        c = min(int((x - self.bx0) / self.cside), self.ncell - 1)
        r = min(int((y - self.by0) / self.cside), self.ncell - 1)
        return r * self.ncell + c + 1

    def yard_cell_at(self, x, y):
        n = self.yard_n
        c = min(max(int(x / self.ycell), 0), n - 1)
        r = min(max(int(y / self.ycell), 0), n - 1)
        return r * n + c + 1

    def cell(self, num):
        return self.indoor[num - 1]

    def neighbours(self, num):
        """The cell and every cell sharing an edge or a corner with it."""
        r, c = divmod(num - 1, self.ncell)
        out = []
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                rr, cc = r + dr, c + dc
                if 0 <= rr < self.ncell and 0 <= cc < self.ncell:
                    out.append(rr * self.ncell + cc + 1)
        return out

    def anchors_of(self, num):
        a = self.anchor_by_short[0x0A00 + num]
        b = self.anchor_by_short[0x0B00 + num]
        return a, b

    @property
    def yard_gw(self):
        return [g for g in self.gateways if g.where == "yard"]

    @property
    def bld_gw(self):
        return [g for g in self.gateways if g.where == "building"]

    @property
    def diagonal(self):
        return self.cside * math.sqrt(2.0)

    @property
    def refs(self):
        """Two survey points that are not cells: 3 m outside and 3 m inside the
        door. The indoor/outdoor threshold is calibrated between them, as in
        section 4-11-4; yard cells are 10 m wide and never sample the strip just
        outside the wall, where the decision is actually made."""
        dx, dy = self.door
        # inward normal of the wall the door is in
        d = [(dy - self.by0, (0, 1)), (self.by0 + self.bside - dy, (0, -1)),
             (dx - self.bx0, (1, 0)), (self.bx0 + self.bside - dx, (-1, 0))]
        n = min(d, key=lambda q: abs(q[0]))[1]
        return {"DO": (dx - 3 * n[0], dy - 3 * n[1], "yard"),
                "DI": (dx + 3 * n[0], dy + 3 * n[1], "indoor")}

    # ------------------------------------------------------------ files
    def save(self, path):
        d = asdict(self)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(d, f, indent=1)

    @classmethod
    def load(cls, path):
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
        d["gateways"] = [Gateway(**g) for g in d.get("gateways", [])]
        d["anchors"] = [Anchor(**a) for a in d.get("anchors", [])]
        d["door"] = tuple(d.get("door", (46.25, 35.0)))
        return cls(**d)


def uwb_address(short):
    """The 8-byte address string the arduino-dw1000 library wants; its short
    address is the first two bytes, little-endian."""
    lo, hi = short & 0xFF, (short >> 8) & 0xFF
    return "%02X:%02X:5B:D5:A9:9A:E2:9C" % (lo, hi)


if __name__ == "__main__":
    s = Site()
    assert len(s.gateways) == 14 and len(s.anchors) == 32
    assert len(s.indoor) == 16 and len(s.yard_cells) == 84
    assert s.indoor_cell_at(36, 36) == 1 and s.indoor_cell_at(64, 64) == 16
    assert s.yard_cell_at(5, 5) == 1 and s.yard_cell_at(95, 95) == 100
    assert s.envelope_depth(50, 50) == 15 and s.envelope_depth(50, 30) == -5
    assert sorted(s.neighbours(1)) == [1, 2, 5, 6] and len(s.neighbours(6)) == 9
    assert uwb_address(0x0A05) == "05:0A:5B:D5:A9:9A:E2:9C"
    a, b = s.anchors_of(6)
    assert a.y == b.y and s.cell(6).y0 < a.y and b.x - a.x > 6
    print("site ok:", len(s.gateways), "gateways,", len(s.anchors), "anchors,",
          len(s.indoor), "indoor cells,", len(s.yard_cells), "yard cells")
