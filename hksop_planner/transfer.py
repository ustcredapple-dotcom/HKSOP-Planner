"""Native HKSOP trace of the terminal adapters at the planned working point.

Use nominal path lengths, ideal specular reflection, and constant beam radii.
A perturbed ray must still hit the specified centers. This model does not find
new intersections for an off-axis beam or predict alignment tolerances.
"""

from copy import deepcopy
from math import dist

from hksop.tools import run

from .geometry import norm, scale, vec

_X = ("x", "y", "z")
_K = ("kx", "ky", "kz")
_POSITION_MM = 1e-6
_DIRECTION = 1e-9
_ORIGIN = (0, 0, 0)


def _linear(row, refs):
    a, b, c = [["*", weight, ref] for weight, ref in zip(row, refs, strict=True)]
    return ["+", ["+", a, b], c]


def _pose(face):
    rows = list(zip(face["u"], face["v"], face["n"], strict=True))

    def apply(p, k):
        positions = [["+", t, _linear(row, p)] for t, row in zip(face["center"], rows, strict=True)]
        return positions, [_linear(row, k) for row in rows]

    return apply


def _drift(length):
    def apply(p, k):
        return [["+", x, ["scale", length, "1", "mm", d]] for x, d in zip(p, k)], k

    return apply


def _reflect(adapter):
    n = vec(adapter["normal"])
    if abs(norm(n) - 1) > _DIRECTION:
        raise ValueError("expected a unit mirror normal")

    def apply(p, k):
        dot = _linear(n, k)
        return p, [["-", d, ["*", 2 * a, dot]] for d, a in zip(k, n)]

    return apply


def transfer(port, adapters):
    """Map a Layer port into sample coordinates and require native trace acceptance."""
    by_id = {a["id"]: a for a in adapters}
    feed = by_id[port["id"]]
    retro = by_id[port["return_adapter"]] if "return_adapter" in port else None
    if feed["kind"] not in ("straight", "fold") or (retro and retro["kind"] != "retro"):
        raise ValueError("incompatible terminal adapter")
    intent = port["intent"]
    inputs = intent["maps"][intent["root"]]["out"]
    vectors = deepcopy(intent["vectors"])
    previous = inputs
    maps, rules = {}, []
    samples = list(port["to_sample"])

    def check(name, field, target, tol):
        ref = f"{name}.{field}"
        rules.append(
            {"use": "accept", "lhs": ref, "cmp": "==", "rhs": target, "tol": tol, "source": ref}
        )

    def stage(name, apply, anchor, position, direction, outputs=None):
        nonlocal previous
        outputs = outputs if outputs is not None else [f"{name}_{i}" for i in range(len(inputs))]
        expr = {}
        for src, dst, channel in zip(previous, outputs, port["channels"], strict=True):
            vectors[dst] = {"frame": "sample", "anchor": anchor}
            p, k = apply([f"{src}.{c}" for c in _X], [f"{src}.{c}" for c in _K])
            for fields, values, expected, tol in (
                (_X, p, position, _POSITION_MM),
                (_K, k, direction, _DIRECTION),
            ):
                for key, value, target in zip(fields, values, expected, strict=True):
                    expr[f"{dst}.{key}"] = value
                    check(dst, key, target, tol)
            for field, key in (("lambda", "wavelength_nm"), ("radius", "radius_mm")):
                expr[f"{dst}.{field}"] = f"{src}.{field}"
                if anchor == "origin":
                    check(dst, field, channel[key], 0)
        maps[name] = {"op": "expr", "in": previous, "out": outputs, "expr": expr}
        previous = outputs

    center, k = feed["center_mm"], feed["output_direction"]
    start = port["position_mm"]
    stage("FacePose", _pose(port["face"]), port["id"], start, port["direction"])
    stage("ToOptic", _drift(dist(start, center)), feed["id"], center, feed["input_direction"])
    if feed["kind"] == "fold":
        stage("Fold", _reflect(feed), feed["id"], center, k)
    stage("Incident", _drift(norm(center)), "origin", _ORIGIN, k, port["to_sample"])
    if retro:
        point = retro["center_mm"]
        stage("ToRetro", _drift(norm(point)), retro["id"], point, retro["input_direction"])
        stage("Reflect", _reflect(retro), retro["id"], point, retro["output_direction"])
        stage("Return", _drift(norm(point)), "origin", _ORIGIN, scale(k, -1), port["from_return"])
        samples.extend(port["from_return"])

    # The first sample visit is internal on a retro path. Never split its power
    # into a second independent source just to expose it as an observation.
    maps["Terminal"] = {"op": "group", "in": inputs, "out": previous, "children": list(maps)}
    doc = {
        "format": "HKSOP/0.7",
        "id": "Terminal_" + intent["id"],
        "mode": "candidate",
        "root": "Terminal",
        "units": deepcopy(intent["units"]),
        "vectors": vectors,
        "maps": maps,
        "constraints": rules,
        "meta": {"sample_visits": samples, "scope": "nominal_geometric_transfer"},
    }
    trace = run("trace", {"document": doc})
    checks = trace.get("comparisons", [])
    if len(checks) != len(rules) or not trace.get("inside_domain_and_windows"):
        raise ValueError("terminal trace unavailable")
    for row in checks:
        if not row["satisfied"]:
            raise ValueError(f"terminal trace missed {row['source']}")
    return {
        "document": doc,
        "verification": {
            "action": "trace",
            "scope": trace["scope"],
            "accepted": True,
            "checks": len(checks),
            "sample_vectors": {
                name: {k: float(x) for k, x in trace["vectors"][name].items()} for name in samples
            },
        },
    }
