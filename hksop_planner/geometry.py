"""Cartesian mounting geometry in the sample frame. Distances are in mm.

Faces have centered right-handed coordinates. Bounds are closed, so a beam
touching an obstacle is blocked. Coil envelopes and beam clearance tests
are conservative and can reject a near miss.
"""

from dataclasses import dataclass
from itertools import pairwise
from math import hypot, isfinite, sqrt

from .grid import standard, validate_grid

Vec = tuple[float, float, float]

# Native layout requires a receiver diameter of at least 1e-7 mm.
MIN_BEAM_RADIUS_MM = 5e-8


def _number(x) -> float:
    if isinstance(x, (int, float)) and not isinstance(x, bool):
        try:
            if isfinite(x):
                return float(x)
        except OverflowError:
            pass
    raise ValueError("expected a finite number")


def vec(v) -> Vec:
    if not isinstance(v, (list, tuple)) or len(v) != 3:
        raise ValueError("expected three coordinates")
    return _number(v[0]), _number(v[1]), _number(v[2])


def add(a, b) -> Vec:
    return a[0] + b[0], a[1] + b[1], a[2] + b[2]


def sub(a, b) -> Vec:
    return a[0] - b[0], a[1] - b[1], a[2] - b[2]


def scale(v, s) -> Vec:
    return v[0] * s, v[1] * s, v[2] * s


def dot(a, b) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def norm(v) -> float:
    return hypot(*v)


def unit(v) -> Vec:
    x, y, z = vec(v)
    length = hypot(x, y, z)
    if not length or not isfinite(length):
        raise ValueError("direction must have finite nonzero length")
    return x / length, y / length, z / length


def cross(a, b) -> Vec:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _axis(v) -> Vec:
    a = vec(v)
    if sorted(map(abs, a)) != [0, 0, 1]:
        raise ValueError("expected a signed Cartesian axis")
    return a


def _fields(d, required):
    if not isinstance(d, dict) or set(d) != set(required.split()):
        raise ValueError(f"expected exactly these geometry fields: {required}")
    if not isinstance(d["id"], str) or not d["id"].strip():
        raise ValueError("geometry id must be a nonempty string")


@dataclass(frozen=True)
class Box:
    lo: Vec
    hi: Vec

    def __post_init__(self):
        object.__setattr__(self, "lo", vec(self.lo))
        object.__setattr__(self, "hi", vec(self.hi))
        if any(a > b for a, b in zip(self.lo, self.hi)):
            raise ValueError("box minimum exceeds maximum")

    def intersects(self, other: "Box") -> bool:
        return all(a <= d and c <= b for a, b, c, d in zip(self.lo, self.hi, other.lo, other.hi))

    def blocks(self, a, b, radius=0.0) -> bool:
        """Clip the finite segment against slabs expanded by the beam radius."""
        r = _number(radius)
        if r < 0:
            raise ValueError("negative beam radius")
        start, end = 0.0, 1.0
        for p, q, lo, hi in zip(vec(a), vec(b), self.lo, self.hi):
            if p == q:
                if not lo - r <= p <= hi + r:
                    return False
                continue
            t0, t1 = (lo - r - p) / (q - p), (hi + r - p) / (q - p)
            start, end = max(start, min(t0, t1)), min(end, max(t0, t1))
            if start > end:
                return False
        return True


@dataclass(frozen=True)
class Face:
    board_id: str
    side: str
    center: Vec
    u: Vec
    v: Vec
    n: Vec
    width: float
    depth: float

    def local(self, worldpoint) -> Vec:
        p = sub(vec(worldpoint), self.center)
        return dot(p, self.u), dot(p, self.v), dot(p, self.n)

    def vector(self, localdirection) -> Vec:
        u, v, h = vec(localdirection)
        return add(add(scale(self.u, u), scale(self.v, v)), scale(self.n, h))

    def world(self, localpoint) -> Vec:
        return add(self.center, self.vector(localpoint))


def world_box(face: Face, center_local, size_local) -> Box:
    """Transform a box on a Cartesian face to its axis-aligned world bounds."""
    size = vec(size_local)
    if min(size) <= 0:
        raise ValueError("box size must be positive")
    center = face.world(center_local)
    half = tuple(abs(x) / 2 for x in face.vector(size))
    return Box(sub(center, half), add(center, half))


@dataclass(frozen=True)
class Board:
    id: str
    center: Vec
    normal: Vec
    u: Vec
    size: Vec
    sides: tuple[str, ...]
    standard_grid: bool = False

    @classmethod
    def from_dict(cls, d) -> "Board":
        has_grid = isinstance(d, dict) and "grid" in d
        _fields(d, "id center_mm normal u size_mm sides" + (" grid" if has_grid else ""))
        if has_grid and d["grid"] != standard():
            raise ValueError("unsupported mounting grid: expected M6, pitch 25, edge 12.5 mm")
        return cls(d["id"], d["center_mm"], d["normal"], d["u"], d["size_mm"], d["sides"], has_grid)

    def __post_init__(self):
        object.__setattr__(self, "center", vec(self.center))
        object.__setattr__(self, "normal", _axis(self.normal))
        object.__setattr__(self, "u", _axis(self.u))
        object.__setattr__(self, "size", vec(self.size))
        if dot(self.normal, self.u) != 0:
            raise ValueError("u must be perpendicular to normal")
        if self.standard_grid:
            validate_grid(standard(), self.size)
        if min(self.size) <= 0:
            raise ValueError("board dimensions must be positive")
        if (
            not isinstance(self.sides, (tuple, list))
            or not self.sides
            or any(side not in ("front", "back") for side in self.sides)
            or len(set(self.sides)) != len(self.sides)
        ):
            raise ValueError("select one or both of front and back without duplicates")
        object.__setattr__(self, "sides", tuple(self.sides))

    def faces(self) -> list[Face]:
        w, d, t = self.size
        result = []
        for side in self.sides:
            n = self.normal if side == "front" else scale(self.normal, -1)
            center = add(self.center, scale(n, t / 2))
            result.append(Face(self.id, side, center, self.u, cross(n, self.u), n, w, d))
        return result

    @property
    def box(self) -> Box:
        return world_box(self.faces()[0], (0, 0, -self.size[2] / 2), self.size)


def obstacle_boxes(d) -> list[Box]:
    """Enclose a solid box or Cartesian annular coil, preserving its central bore.

    Split each quadrant into strips, sampling the inner radius at the far
    edge and the outer radius at the near edge. Equal steps in squared
    distance bound the radial overestimate even near a tangent.
    """
    if isinstance(d, dict) and d.get("kind") == "box":
        _fields(d, "id kind min_mm max_mm")
        return [Box(d["min_mm"], d["max_mm"])]
    if not isinstance(d, dict) or d.get("kind") != "coil":
        raise ValueError("obstacle kind must be box or coil")
    _fields(d, "id kind center_mm axis inner_radius_mm outer_radius_mm thickness_mm")
    c = vec(d["center_mm"])
    axis = _axis(d["axis"])
    r, outer = _number(d["inner_radius_mm"]), _number(d["outer_radius_mm"])
    h = _number(d["thickness_mm"]) / 2
    if not 0 <= r < outer or h <= 0:
        raise ValueError("coil needs 0 <= inner < outer and positive thickness")
    z = next(i for i, a in enumerate(axis) if a)
    x, y = (z + 1) % 3, (z + 2) % 3
    # Split at the bore radius as well so very small bores stay open.
    steps = 24
    edges = sorted({radius * sqrt(i / steps) for radius in (r, outer) for i in range(steps + 1)})
    boxes = []
    for a, b in pairwise(edges):
        near = sqrt(max(0.0, (r - b) * (r + b)))
        far = sqrt((outer - a) * (outer + a))
        for xlo, xhi in ((a, b), (-b, -a)):
            for ylo, yhi in ((near, far), (-far, -near)) if near else ((-far, far),):
                lo, hi = list(c), list(c)
                lo[x], hi[x] = c[x] + xlo, c[x] + xhi
                lo[y], hi[y] = c[y] + ylo, c[y] + yhi
                lo[z], hi[z] = c[z] - h, c[z] + h
                boxes.append(Box(lo, hi))
    return boxes
