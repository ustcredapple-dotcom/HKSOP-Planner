"""Reserve conservative envelopes for breadboard support posts."""

from dataclasses import dataclass
from itertools import product
from math import ceil

from .geometry import Board, Box, Face, Vec, _number, world_box
from .grid import EDGE_MM, MIN_POST_MM, PITCH_MM, counts, hole, physical_key

_POST_FIELDS = {"board_id", "side", "ij", "diameter_mm", "length_mm"}
_CATALOG_LENGTHS = (25, 50, 75, 100, 150, 200, 250, 300, 350, 400)
_CORNER_REACH = 3  # Grid pitches in total from the first legal corner hole.
_CHOICE_LIMIT = 256  # Candidate visits per face after the collision screen.


def _dimensions(diameter, length):
    diameter, length = _number(diameter), _number(length)
    if diameter < MIN_POST_MM or length <= 0:
        raise ValueError(f"posts require diameter at least {MIN_POST_MM} mm and positive length")
    return diameter, length


@dataclass(frozen=True)
class Post:
    board_id: str
    side: str
    ij: tuple[int, int]
    diameter_mm: float
    length_mm: float

    def __post_init__(self):
        if not isinstance(self.board_id, str) or not self.board_id.strip():
            raise ValueError("post board ID must be a nonempty string")
        if self.side not in ("front", "back"):
            raise ValueError("post side must be front or back")
        if (
            not isinstance(self.ij, (list, tuple))
            or len(self.ij) != 2
            or any(type(i) is not int or i < 0 for i in self.ij)
        ):
            raise ValueError("post requires two nonnegative integer hole indices")
        diameter, length = _dimensions(self.diameter_mm, self.length_mm)
        object.__setattr__(self, "ij", tuple(self.ij))
        object.__setattr__(self, "diameter_mm", diameter)
        object.__setattr__(self, "length_mm", length)

    @classmethod
    def read(cls, d) -> "Post":
        if not isinstance(d, dict) or set(d) != _POST_FIELDS:
            raise ValueError("post requires board_id, side, ij, diameter_mm and length_mm")
        return cls(**d)

    def data(self):
        return {
            "board_id": self.board_id,
            "side": self.side,
            "ij": list(self.ij),
            "diameter_mm": self.diameter_mm,
            "length_mm": self.length_mm,
        }


@dataclass(frozen=True)
class _Placement:
    post: Post
    face: Face
    local: Vec
    box: Box

    @property
    def key(self):
        return physical_key(self.face, self.post.ij)

    def data(self):
        u, v, _ = self.local
        length = self.post.length_mm
        data = dict(
            self.post.data(),
            center_mm=list(self.face.world(self.local)),
            end_mm=list(self.face.world((u, v, length))),
            envelope_mm=[list(self.box.lo), list(self.box.hi)],
        )
        if self.post.diameter_mm == MIN_POST_MM and length in _CATALOG_LENGTHS:
            data["catalog_model"] = f"LBTEK OP1.5-{int(length)}B6"
        return data


def _place(post: Post, face: Face) -> _Placement:
    local = hole(face, post.ij)
    u, v, _ = local
    diameter, length = post.diameter_mm, post.length_mm
    edge = min(face.width / 2 - abs(u), face.depth / 2 - abs(v))
    if edge < diameter / 2:
        raise ValueError("post footprint extends past the board edge")
    box = world_box(face, (u, v, length / 2), (diameter, diameter, length))
    return _Placement(post, face, local, box)


def _locate(post: Post, board: Board) -> _Placement:
    if post.board_id != board.id or post.side not in board.sides:
        raise ValueError("post must reference an exposed side of its board")
    face = next(f for f in board.faces() if f.side == post.side)
    return _place(post, face)


def describe(post: Post, board: Board) -> dict:
    return _locate(post, board).data()


def _corner_holes(face, diameter):
    nx, ny = counts(face)
    inset = max(0, ceil((diameter / 2 - EDGE_MM) / PITCH_MM))
    offsets = [(i, d - i) for d in range(_CORNER_REACH + 1) for i in range(d + 1)]
    for sx, sy in product((1, -1), repeat=2):
        corner = []
        for di, dj in offsets:
            x, y = inset + di, inset + dj
            if 2 * x < nx - 1 and 2 * y < ny - 1:
                corner.append((x if sx == 1 else nx - 1 - x, y if sy == 1 else ny - 1 - y))
        yield corner


def _select(corners):
    # Trying the most constrained corner first leaves more room for a retry.
    corners = sorted(corners, key=len)
    selected = []
    remaining = _CHOICE_LIMIT

    def search(index):
        nonlocal remaining
        if index == len(corners):
            return True
        for choice in corners[index]:
            if not remaining:
                return False
            remaining -= 1
            if any(choice.box.intersects(prior.box) for prior in selected):
                continue
            selected.append(choice)
            if search(index + 1):
                return True
            selected.pop()
        return False

    return selected if search(0) else None


def allocate(boards, options, obstacles, fixed, generate, diameter, length, reject):
    """Check fixed posts or reserve four nearby corner holes on one face per board."""
    if not generate and not fixed:
        return []
    if generate:
        if fixed:
            reject("support_mode")
            return None
        try:
            diameter, length = _dimensions(diameter, length)
        except ValueError:
            reject("support_dimensions")
            return None

    by_id = {board.id: board for board in boards}
    board_boxes = [(board.id, board.box) for board in boards]
    occupied = {
        physical_key(option.face, option.adapter["hole_ij"])
        for option in options
        if option.adapter.get("hole_ij") is not None
    }
    chosen = []

    def conflict(placement):
        box = placement.box
        if placement.key in occupied:
            return "support_hole_occupied"
        if any(
            board_id != placement.post.board_id and box.intersects(b) for board_id, b in board_boxes
        ):
            return "support_intersects_board"
        if any(box.intersects(b) for _, b in obstacles):
            return "support_intersects_obstacle"
        if any(box.intersects(option.body) for option in options):
            return "support_intersects_adapter"
        if any(box.blocks(*beam) for option in options for beam in option.beams):
            return "support_blocks_beam"
        if any(box.intersects(prior.box) for prior in chosen):
            return "support_intersects_post"
        return None

    def reserve(placements):
        chosen.extend(placements)
        occupied.update(placement.key for placement in placements)

    for post in fixed:
        board = by_id.get(post.board_id)
        if board is None:
            reject("support_unknown_board")
            return None
        try:
            placement = _locate(post, board)
        except ValueError:
            reject("support_invalid_location")
            return None
        reason = conflict(placement)
        if reason:
            reject(reason)
            return None
        reserve([placement])

    def preference(face):
        return sum(option.face == face for option in options), face.side != "back"

    if generate:
        for board in boards:
            for face in sorted(board.faces(), key=preference):
                corners = []
                try:
                    for indices in _corner_holes(face, diameter):
                        candidates = [
                            _place(Post(board.id, face.side, ij, diameter, length), face)
                            for ij in indices
                        ]
                        corners.append(
                            [candidate for candidate in candidates if not conflict(candidate)]
                        )
                except ValueError:
                    continue
                placements = _select(corners)
                if placements:
                    reserve(placements)
                    break
            else:
                reject(f"support_no_placement:{board.id}")
                return None

    return [placement.data() for placement in chosen]
