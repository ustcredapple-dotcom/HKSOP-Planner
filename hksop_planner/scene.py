"""Frame resources, mount capabilities and design search bounds."""

from copy import deepcopy
from dataclasses import asdict, dataclass, field, replace
from math import isfinite

from .geometry import Board, Box, add, cross, dot, obstacle_boxes, scale, sub, vec
from .grid import MIN_POST_MM, standard
from .supports import Post, describe

X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
NORMALS = (Z, scale(Z, -1), X, scale(X, -1), Y, scale(Y, -1))


def fields(d, names):
    if not isinstance(d, dict) or set(d) - set(names.split()):
        raise ValueError(f"expected an object with fields drawn from {names}")


def positive(x, *, zero=False):
    if type(x) not in (int, float) or not isfinite(x) or x < 0 or (not zero and x == 0):
        raise ValueError(f"invalid dimension or bound {x!r}")
    return x


def sizes(seq):
    if not isinstance(seq, (list, tuple)) or not seq:
        raise ValueError("expected nonempty list of dimensions")
    return tuple(positive(x) for x in seq)


@dataclass(frozen=True)
class Mount:
    heights_mm: tuple = (50,)
    max_overhang_mm: float = 0
    roles: tuple = ("feed", "retro")

    def __post_init__(self):
        object.__setattr__(self, "heights_mm", sizes(self.heights_mm))
        positive(self.max_overhang_mm, zero=True)
        if (
            not isinstance(self.roles, (list, tuple))
            or not self.roles
            or any(role not in ("feed", "retro") for role in self.roles)
        ):
            raise ValueError("mount roles must contain feed and/or retro")


@dataclass(frozen=True)
class Settings:
    distances_mm: tuple = (160, 240, 320, 400)
    setback_mm: float = 45
    foot_mm: float = 32
    clear_radius_mm: float = 12.7
    clearance_mm: float = 1
    min_distance_mm: float = 40
    budget: int = 50000
    support_diameter_mm: float = MIN_POST_MM
    support_length_mm: float = 50

    def __post_init__(self):
        object.__setattr__(self, "distances_mm", sizes(self.distances_mm))
        for d in (self.setback_mm, self.foot_mm, self.clear_radius_mm, self.min_distance_mm):
            positive(d)
        positive(self.clearance_mm, zero=True)
        positive(self.support_length_mm)
        if positive(self.support_diameter_mm) < MIN_POST_MM:
            raise ValueError("frame support posts must be at least 38 mm in diameter")
        if type(self.budget) is not int or self.budget < 1:
            raise ValueError("budget must be a positive integer")
        if self.clear_radius_mm > self.foot_mm / 2:
            raise ValueError("foot_mm envelope must contain clear aperture diameter")


def board_data(b):
    return {
        "id": b.id,
        "center_mm": b.center,
        "normal": b.normal,
        "u": b.u,
        "size_mm": b.size,
        "sides": b.sides,
        **({"grid": standard()} if b.standard_grid else {}),
    }


@dataclass
class Scene:
    sample_origin: tuple
    keepouts: list
    boards: list[Board]
    obstacles: list[tuple[str, Box]]
    mounts: dict[str, Mount]
    stock: list[Board]
    settings: Settings
    supports: list[Post]
    default: Mount = field(default_factory=Mount)

    @classmethod
    def read(cls, raw, settings):
        fields(raw, "boards obstacles mounts stock default_mount sample_origin_mm supports")
        raw = deepcopy(raw)
        origin = vec(raw.get("sample_origin_mm", (0, 0, 0)))
        for key in ("boards", "obstacles", "stock", "supports"):
            if key in raw and not isinstance(raw[key], list):
                raise ValueError(f"{key} must be an array")
        for item in raw.get("boards", []) + raw.get("obstacles", []):
            if not isinstance(item, dict):
                # Malformed frame input uses the same exception as invalid field values.
                raise ValueError("expected an object for a board or obstacle")  # noqa: TRY004
            for key in ("center_mm", "min_mm", "max_mm"):
                if key in item:
                    item[key] = sub(vec(item[key]), origin)
        fields(settings, " ".join(asdict(Settings())))
        cfg = Settings(**settings)
        boards = [Board.from_dict(d) for d in raw.get("boards", [])]
        obstacles = [(d["id"], box) for d in raw.get("obstacles", []) for box in obstacle_boxes(d)]
        ids = [b.id for b in boards] + [d["id"] for d in raw.get("obstacles", [])]
        if len(ids) != len(set(ids)) or (not boards and any(i.startswith("auto_") for i in ids)):
            raise ValueError("frame IDs must be unique (auto_ reserved during synthesis)")
        for i, b in enumerate(boards):
            # Fixtures may touch the support face. Positive-volume overlap
            # with a fixed board is inconsistent input even away from all rays.
            bounds = b.box
            for name, obs in obstacles:
                if all(
                    min(hi, top) - max(lo, base) > 1e-9
                    for lo, hi, base, top in zip(bounds.lo, bounds.hi, obs.lo, obs.hi)
                ):
                    raise ValueError(f"fixed board {b.id} overlaps obstacle {name}")
            if any(b.box.intersects(prev.box) for prev in boards[:i]):
                raise ValueError("fixed board envelopes intersect")

        def mount(row):
            fields(row, "heights_mm max_overhang_mm roles")
            return Mount(**row)

        mm = raw.get("mounts", {})
        if not isinstance(mm, dict) or set(mm) - {b.id for b in boards}:
            raise ValueError("mount references unknown board")
        mounts = {k: mount(v) for k, v in mm.items()}
        supports = [Post.read(row) for row in raw.get("supports", [])]
        by_id = {b.id: b for b in boards}
        for post in supports:
            if post.board_id not in by_id or not by_id[post.board_id].standard_grid:
                raise ValueError("a fixed support needs a known board with a declared M6 grid")
            describe(post, by_id[post.board_id])
        stock = []
        if boards and "stock" in raw:
            raise ValueError("choose a fixed frame or design from stock")
        if not boards:
            specs = raw.get("stock", [{"size_mm": [200, 150, 12], "sides": ["front"]}])
            for spec in specs:
                fields(spec, "size_mm sides normals grid")
                if spec.get("grid", standard()) != standard():
                    raise ValueError("stock must use the standard M6 grid")
                for normal in spec.get("normals", NORMALS):
                    u = Y if abs(dot(vec(normal), X)) else X
                    blank = Board(
                        "blank", (0, 0, 0), normal, u, spec["size_mm"], spec["sides"], True
                    )
                    stock.append(blank)
                    # Rotate rectangular stock in its plane without flipping its usable side.
                    if blank.size[0] != blank.size[1]:
                        stock.append(replace(blank, u=cross(blank.normal, blank.u)))
            if not stock:
                raise ValueError("no allowed stock orientations")
        return cls(
            origin,
            raw.get("obstacles", []),
            boards,
            obstacles,
            mounts,
            stock,
            cfg,
            supports,
            mount(raw.get("default_mount", {})),
        )

    def propose(self, key, ray, role):
        """For an empty frame, put a stock face at optical height below a sample ray."""
        if role not in self.default.roles:
            return
        for blank in self.stock:
            for face in blank.faces():
                if dot(face.n, ray) > 1e-10:
                    continue
                for h in self.default.heights_mm:
                    for distance in self.settings.distances_mm:
                        p = scale(ray, distance)
                        center = add(p, scale(face.n, -(h + blank.size[2] / 2)))
                        yield Board(
                            "auto_" + key,
                            center,
                            blank.normal,
                            blank.u,
                            blank.size,
                            blank.sides,
                            True,
                        )
