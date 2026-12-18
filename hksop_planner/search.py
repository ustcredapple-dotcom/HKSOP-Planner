"""Joint finite search. A free first port cannot preempt a required later mount."""

from collections import Counter
from copy import deepcopy
from dataclasses import asdict

from .adapters import ZERO, Job, placements
from .geometry import scale
from .intent import candidates, document
from .layer import handoff
from .scene import Scene, board_data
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

    def assign(self, remaining, boards, chosen):
        if not remaining:
            return boards, chosen
        job = remaining[0]
        for b, active in self.hosts(job, boards, chosen):
            mount = self.scene.mounts.get(b.id, self.scene.default)
            for face in b.faces():
                self.tick()
                for option in placements(face, job, mount, self.scene.settings, self.reject):
                    self.tick()
                    if self.free(option, active, chosen):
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
        "format": "HKSOP-Planner/0.1",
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
    score, report, boards, opts = result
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
        }
        for o in opts
    ]
    layer["boards"] = [board_data(b) for b in boards]
    # Boards/obstacles in replay_frame are already sample-centered.
    out["replay_frame"] = {
        "boards": layer["boards"],
        "obstacles": scene.keepouts,
        "default_mount": asdict(scene.default),
        "mounts": {k: asdict(v) for k, v in scene.mounts.items()},
    }
    layer["obstacles"] = out["obstacles"]
    layer["sample_origin_mm"] = scene.sample_origin
    layer["faces"] = [asdict(f) for b in boards for f in b.faces()]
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
            "mount_holes_and_supports",
            "component_selection",
            "windows_and_calibration",
            "power_and_polarization_transfer",
            "upstream_layer_layout",
        ],
    )
