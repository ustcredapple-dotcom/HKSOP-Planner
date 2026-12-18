"""Joint finite search. A free first port cannot preempt a required later mount."""

from collections import Counter
from copy import deepcopy
from dataclasses import asdict, replace

from .adapters import ZERO, Job, placements
from .geometry import scale
from .grid import MIN_POST_MM, anchors, face_grid, hole, physical_key, standard
from .intent import candidates, document
from .layer import handoff
from .scene import Scene, board_data
from .supports import allocate
from .transfer import transfer


class Exhausted(Exception):
    pass


class Search:
    def __init__(self, scene):
        self.scene = scene
        self.reasons = Counter()
        self.visits = 0
        self.direction_sets = 0

    def tick(self):
        if self.visits >= self.scene.settings.budget:
            raise Exhausted
        self.visits += 1

    def reject(self, why):
        self.reasons[why] += 1
        return False

    def free_board(self, board, boards, chosen):
        box = board.box
        for name, obs in self.scene.obstacles:
            if box.intersects(obs):
                return self.reject("stock_intersects:" + name)
        if any(box.intersects(b.box) for b in boards):
            return self.reject("stock_intersects_board")
        if any(box.intersects(o.body) or any(box.blocks(*s) for s in o.beams) for o in chosen):
            return self.reject("stock_blocks_assignment")
        return True

    def free(self, option, boards, chosen):
        for name, obs in self.scene.obstacles:
            if obs.intersects(option.body) or any(obs.blocks(*s) for s in option.beams):
                return self.reject("obstacle:" + name)
        for board in boards:
            box = board.box
            if board.id != option.face.board_id and box.intersects(option.body):
                return self.reject("mount_intersects:" + board.id)
            if any(box.blocks(*s) for s in option.beams):
                return self.reject("beam_intersects:" + board.id)
        for prior in chosen:
            if option.conflict(prior):
                return self.reject("shared_space:" + prior.adapter["id"])
            if prior.port and option.port:
                a, b = prior.port, option.port
                if (a["board_id"], a["side"]) == (b["board_id"], b["side"]) and all(
                    abs(a["local_mm"][i] - b["local_mm"][i])
                    <= prior.adapter["beam_radius_mm"] + option.adapter["beam_radius_mm"]
                    for i in (0, 1)
                ):
                    return self.reject("shared_port")
        return True

    def hosts(self, job, boards, chosen):
        for b in boards:
            yield b, boards
        for new in self.scene.propose(job.id, job.ray, job.role):
            self.tick()
            if self.free_board(new, boards, chosen):
                yield new, boards + [new]

    def anchored(self, board, option, chosen):
        face = option.face
        if not board.standard_grid:
            # A previously built board of unknown pattern remains geometry only.
            yield replace(option, adapter={**option.adapter, "hole_ij": None})
            return
        used = {
            physical_key(o.face, o.adapter["hole_ij"])
            for o in chosen
            if o.face.board_id == board.id
        }
        foot = option.adapter["mount_local_mm"]
        found = False
        for idx in anchors(face, foot, self.scene.settings.foot_mm / 2):
            if physical_key(face, idx) in used:
                self.reject("occupied_hole:" + board.id)
                continue
            found = True
            local = hole(face, idx)
            # The screw is inside the foot. Never snap the optical center to a screw.
            yield replace(
                option,
                adapter={
                    **option.adapter,
                    "hole_ij": idx,
                    "hole_local_mm": local,
                    "hole_mm": face.world(local),
                    "thread": "M6",
                },
            )
        if not found:
            self.reject("no_free_M6_hole:" + board.id)

    def assign(self, remaining, boards, chosen):
        cfg = self.scene.settings
        # Discard an impossible partial frame before enumerating later axes.
        # Reallocate from scratch on each extension so choices stay movable.
        if chosen:
            if remaining:
                latest = chosen[-1]
                box = boards[-1].box
                for nxt in remaining:
                    ray = (ZERO, scale(nxt.ray, cfg.min_distance_mm), nxt.radius + cfg.clearance_mm)
                    if latest.body.blocks(*ray) or (not self.scene.boards and box.blocks(*ray)):
                        self.reject("blocks_required_segment:" + nxt.id)
                        return None
            supports = allocate(
                boards,
                chosen,
                self.scene.obstacles,
                self.scene.supports,
                not self.scene.boards,
                cfg.support_diameter_mm,
                cfg.support_length_mm,
                self.reject,
            )
            if supports is None:
                return None
            if not remaining:
                return boards, chosen, supports
        job = remaining[0]
        for b, active in self.hosts(job, boards, chosen):
            mount = self.scene.mounts.get(b.id, self.scene.default)
            for face in b.faces():
                self.tick()
                for raw in placements(face, job, mount, cfg, self.reject):
                    self.tick()
                    if not self.free(raw, active, chosen):
                        continue
                    for option in self.anchored(b, raw, chosen):
                        self.tick()
                        result = self.assign(remaining[1:], active, chosen + [option])
                        if result:
                            return result
        self.reject("no_assignment:" + job.id)
        return None

    def prefix_clear(self, jobs):
        # All routes contain this interval, regardless of the host chosen.
        cfg = self.scene.settings
        for job in jobs:
            end = scale(job.ray, cfg.min_distance_mm)
            for name, obs in self.scene.obstacles:
                if obs.blocks(ZERO, end, job.radius + cfg.clearance_mm):
                    return self.reject("obstacle:" + name)
        return True

    def solve(self, requirements):
        for score, selected, report in candidates(requirements):
            self.tick()
            self.direction_sets += 1
            jobs = []
            for i, axis in enumerate(requirements["axes"], 1):
                k = tuple(selected[axis["id"]])
                jobs.append(Job(f"P{i}", axis, "feed", k))
                if axis.get("retro"):
                    jobs.append(Job(f"R{i}", axis, "retro", k))
            if not self.prefix_clear(jobs):
                continue
            result = self.assign(jobs, self.scene.boards, [])
            if result:
                return score, report, *result
        return None


def solve(requirements, frame, settings):
    scene = Scene.read(frame, settings)
    sample = document(requirements)
    search = Search(scene)
    exhausted = False
    try:
        result = search.solve(requirements)
    except Exhausted:
        result, exhausted = None, True
    diagnostics = {
        "visits": search.visits,
        "direction_sets": search.direction_sets,
        "budget_exhausted": exhausted,
        "rejected": dict(search.reasons),
    }
    out = {
        "format": "HKSOP-Planner/0.2",
        "engineering_standard": {"grid": standard(), "min_support_diameter_mm": MIN_POST_MM},
        "sample": sample,
        "diagnostics": diagnostics,
        "settings": asdict(scene.settings),
        "frame_mode": "fixed" if scene.boards else "synthesized",
        "sample_origin_mm": scene.sample_origin,
        "obstacles": scene.keepouts,
    }
    if not result:
        reason = (
            "budget"
            if exhausted
            else "no_joint_placement"
            if search.direction_sets
            else "no_accepted_directions"
        )
        return dict(out, status="unknown", reason=reason)
    score, report, boards, opts, supports = result
    ports = [o.port for o in opts if o.port]
    # Keep the original intent intact. Freeze a second native graph for replay.
    selected_sample = deepcopy(sample)
    selected_sample["mode"] = "candidate"
    for name, value in report["factors"].items():
        selected_sample["factors"][name]["value"] = value
    layer = handoff(ports)
    layer["reserved"] = [
        {
            "adapter": o.adapter["id"],
            "board_id": o.face.board_id,
            "side": o.face.side,
            "envelope_mm": o.adapter["envelope_mm"],
            "segments_mm": o.beams,
            "hole_ij": o.adapter["hole_ij"],
        }
        for o in opts
    ]
    layer["boards"] = [board_data(b) for b in boards]
    layer["engineering_standard"] = out["engineering_standard"]
    layer["supports"] = supports
    layer["grid_unconfirmed"] = [b.id for b in boards if not b.standard_grid]
    layer["supports_unconfirmed"] = [
        b.id for b in boards if not any(p["board_id"] == b.id for p in supports)
    ]
    # Boards/obstacles in replay_frame are already sample-centered.
    out["replay_frame"] = {
        "boards": layer["boards"],
        "supports": [
            {key: p[key] for key in ("board_id", "side", "ij", "diameter_mm", "length_mm")}
            for p in supports
        ],
        "obstacles": scene.keepouts,
        "default_mount": asdict(scene.default),
        "mounts": {k: asdict(v) for k, v in scene.mounts.items()},
    }
    layer["obstacles"] = out["obstacles"]
    layer["sample_origin_mm"] = scene.sample_origin
    layer["faces"] = [
        {**asdict(f), "grid": face_grid(f) if b.standard_grid else None}
        for b in boards
        for f in b.faces()
    ]
    adapters = [o.adapter for o in opts]
    faces = {o.adapter["id"]: asdict(o.face) for o in opts}
    layer["adapters"] = adapters
    for i, port in enumerate(layer["ports"]):
        port["face"] = faces[port["id"]]
        port["to_sample"] = [f"In_{i}_{j}" for j in range(len(port["channels"]))]
        if requirements["axes"][i].get("retro"):
            port["return_adapter"] = f"R{i + 1}"
            port["from_return"] = [f"Back_{i}_{j}" for j in range(len(port["channels"]))]
        port["transfer"] = transfer(port, adapters)
        for name, fields in port["transfer"]["verification"]["sample_vectors"].items():
            goal = report["sample_vectors"][name]
            for key, value in fields.items():
                tol = 1e-6 if key in ("x", "y", "z") else 1e-9
                if abs(value - goal[key]) > tol:
                    raise ValueError(f"terminal missed {name}.{key} at sample")
    return dict(
        out,
        status="candidate",
        total_error_deg=score,
        selection=report,
        selected_sample=selected_sample,
        adapters=adapters,
        layer=layer,
        pending=[
            *(["existing_board_grid"] if layer["grid_unconfirmed"] else []),
            *(["existing_frame_supports"] if layer["supports_unconfirmed"] else []),
            "post_far_end_anchorage_and_stiffness",
            "mount_fasteners_and_thread_depth",
            "component_selection",
            "windows_and_calibration",
            "power_and_polarization_transfer",
            "upstream_layer_layout",
        ],
    )
