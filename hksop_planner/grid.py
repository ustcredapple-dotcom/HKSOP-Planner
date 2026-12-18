"""Engineering standard for a new breadboard. Indexing starts at each face's lower left."""

from itertools import product
from math import ceil, floor, isfinite

EDGE_MM = 12.5
PITCH_MM = 25
THREAD = "M6"
MIN_POST_MM = 38


def standard():
    return {"thread": THREAD, "pitch_mm": PITCH_MM, "edge_mm": EDGE_MM}


def _count(length):
    # Two identical edge margins and N - 1 inter-hole distances.
    if type(length) not in (float, int) or not isfinite(length):
        raise ValueError("expected a finite board size")
    n = round((length - 2 * EDGE_MM) / PITCH_MM) + 1
    if n < 1 or abs(length - (2 * EDGE_MM + (n - 1) * PITCH_MM)) > 1e-8:
        raise ValueError("12.5 mm margins on both edges require sizes divisible by 25 mm")
    return n


def validate_grid(spec, size):
    if spec != standard():
        raise ValueError("use an M6 grid with pitch_mm 25 and edge_mm 12.5")
    return _count(size[0]), _count(size[1])


def counts(face):
    return _count(face.width), _count(face.depth)


def hole(face, ij):
    """Return the face-centered local point for a valid pair of integer indices."""
    if not isinstance(ij, (tuple, list)) or len(ij) != 2:
        raise ValueError("expected two integer hole indices")
    if any(type(i) is not int or not 0 <= i < n for i, n in zip(ij, counts(face))):
        raise ValueError("hole index outside the board grid")
    return (
        EDGE_MM + PITCH_MM * ij[0] - face.width / 2,
        EDGE_MM + PITCH_MM * ij[1] - face.depth / 2,
        0,
    )


def physical_key(face, ij):
    """Opposite faces share a screw column until independent blind depths are proven."""
    _, ny = counts(face)
    return face.board_id, ij[0], ij[1] if face.side == "front" else ny - 1 - ij[1]


def anchors(face, foot, half):
    """Rank holes in the base. Keep at least the nominal M6 radius inside the base."""
    ranges = []
    for x, w, n in zip(foot, (face.width, face.depth), counts(face)):
        pos = x + w / 2 - EDGE_MM
        lo = max(0, ceil((pos - half + 3 - 1e-9) / PITCH_MM))
        hi = min(n - 1, floor((pos + half - 3 + 1e-9) / PITCH_MM))
        ranges.append(range(lo, hi + 1))

    def distance(idx):
        p = hole(face, idx)
        return (foot[0] - p[0]) ** 2 + (foot[1] - p[1]) ** 2

    return sorted(product(*ranges), key=distance)


def face_grid(face):
    return {
        **standard(),
        "count_uv": counts(face),
        "first_local_mm": hole(face, (0, 0)),
        "index_base": 0,
    }
