"""Project sample rays onto reachable optical planes and map standard ports to them."""

from dataclasses import dataclass
from math import acos, degrees

from .geometry import Box, Face, Vec, dot, norm, scale, sub, unit, world_box
from .scene import Mount, Settings, X, Y

ZERO = (0, 0, 0)
CARDINAL = (X, scale(X, -1), Y, scale(Y, -1))


@dataclass(frozen=True)
class Job:
    id: str
    axis: dict
    role: str
    k: Vec  # incident propagation toward the sample

    @property
    def ray(self):
        return self.k if self.role == "retro" else scale(self.k, -1)

    @property
    def radius(self):
        return max(c["radius_mm"] for c in self.axis["channels"])


@dataclass(frozen=True)
class Option:
    face: Face
    body: Box
    beams: tuple
    adapter: dict
    port: dict | None

    def conflict(self, other):
        return (
            self.body.intersects(other.body)
            or any(self.body.blocks(*b) for b in other.beams)
            or any(other.body.blocks(*b) for b in self.beams)
        )


def hits(face, job, mount, cfg):
    # Dot(t * ray - center, n) = height. Coplanar rays admit a range of t.
    slope = dot(job.ray, face.n)
    for h in mount.heights_mm:
        offset = h + dot(face.center, face.n)
        if abs(slope) < 1e-12:
            if abs(offset) > 1e-8:
                continue
            values = cfg.distances_mm
        else:
            values = [offset / slope]
        for distance in values:
            if distance >= cfg.min_distance_mm:
                yield face.local(scale(job.ray, distance))


def _inside(face, p, margin):
    return min(face.width / 2 - abs(p[0]), face.depth / 2 - abs(p[1])) >= margin


def _foot(face, p, margin):
    # Clamp the base to the edge when a real extension capability is supplied.
    return tuple(
        max(-w / 2 + margin, min(w / 2 - margin, x)) for x, w in zip(p, (face.width, face.depth))
    ) + (0,)


def _body(face, foot, p, half):
    # Reserve a column down to the face and the entire cantilever overhang.
    size = [abs(foot[i] - p[i]) + 2 * half for i in (0, 1)] + [p[2] + half]
    center = [(foot[i] + p[i]) / 2 for i in (0, 1)] + [size[2] / 2]
    return world_box(face, center, size)


def placements(face: Face, job: Job, mount: Mount, cfg: Settings, reject):
    if job.role not in mount.roles:
        reject("mount_role")
        return
    half = cfg.foot_mm / 2
    r = job.radius + cfg.clearance_mm
    if min(face.width, face.depth) < cfg.foot_mm:
        reject("base_size")
        return
    for p in hits(face, job, mount, cfg):
        h = p[2]
        if h <= max(r, half):
            reject("optical_height")
            continue
        foot = _foot(face, p, half)
        on_face = _inside(face, p, half)
        extension = max(0.0, abs(p[0]) - face.width / 2, abs(p[1]) - face.depth / 2)
        if not on_face and (
            extension <= 0 or extension > mount.max_overhang_mm + 1e-8 or job.role == "retro"
        ):
            reject("footprint")
            continue
        point = face.world(p)
        body = _body(face, foot, p, half)
        common = {
            "id": job.id,
            "axis": job.axis["id"],
            "board_id": face.board_id,
            "side": face.side,
            "center_mm": point,
            "local_center_mm": p,
            "mount_local_mm": foot,
            "mount_mm": face.world(foot),
            "envelope_mm": [body.lo, body.hi],
            "overhang_mm": extension,
            "beam_radius_mm": job.radius,
            "clear_radius_mm": cfg.clear_radius_mm,
        }
        if job.role == "retro":
            if r > cfg.clear_radius_mm:
                reject("aperture")
                continue
            adapter = dict(
                **common,
                kind="retro",
                input_direction=job.k,
                normal=scale(job.k, -1),
                output_direction=scale(job.k, -1),
                incidence_deg=0,
                aperture_margin_mm=cfg.clear_radius_mm - r,
            )
            yield Option(face, body, ((ZERO, point, r),), adapter, None)
            continue
        # Prefer an already aligned port. Avoid a U-turn into the feed.
        order = sorted(CARDINAL, key=lambda d: norm(sub(face.vector(d), job.k)) > 1e-10)
        for d in order:
            incoming = face.vector(d)
            if not on_face and any(
                abs(p[i] - foot[i]) > 1e-8 and (p[i] - foot[i]) * d[i] <= 0 for i in (0, 1)
            ):
                continue
            local = sub(p, scale(d, cfg.setback_mm + extension))
            if not _inside(face, local, r):
                reject("port_outside")
                continue
            start = face.world(local)
            if body.blocks(start, start, r):
                reject("port_inside_mount")
                continue
            delta = sub(job.k, incoming)
            kind = "straight" if norm(delta) < 1e-10 else "fold"
            if dot(job.k, incoming) < -1 + 1e-10:
                reject("reversal_into_feed")
                continue
            normal = unit(delta) if kind == "fold" else None
            incidence = abs(dot(normal, incoming)) if normal else 1
            margin = cfg.clear_radius_mm - r / incidence
            if margin < 0:
                reject("aperture")
                continue
            # For near-reversal the outgoing beam can clip the Layer port.
            if world_box(face, local, (2 * r,) * 3).blocks(point, ZERO, r):
                reject("return_into_port")
                continue
            port = {
                "id": job.id,
                "axis": job.axis["id"],
                "board_id": face.board_id,
                "side": face.side,
                "size_mm": [face.width, face.depth],
                "local_mm": local,
                "local_direction": d,
                "position_mm": start,
                "direction": incoming,
                "channels": job.axis["channels"],
            }
            adapter = dict(
                **common,
                kind=kind,
                input_direction=incoming,
                normal=normal,
                output_direction=job.k,
                incidence_deg=degrees(acos(min(1, incidence))),
                aperture_margin_mm=margin,
            )
            yield Option(face, body, ((start, point, r), (point, ZERO, r)), adapter, port)
