"""Public, side-effect-free entry points."""

from copy import deepcopy
from itertools import combinations
from math import cos, radians, sin

from .geometry import add, cross, dot, scale, unit
from .intent import document, requirements_from_document
from .scene import fields, positive
from .search import solve


def _tilt(direction, about, deg):
    k, n = unit(direction), unit(about)
    c, s = cos(radians(deg)), sin(radians(deg))
    return list(add(add(scale(k, c), scale(cross(n, k), s)), scale(n, dot(n, k) * (1 - c))))


def _mot(recipe):
    """Three independent incoming axes. Reverse visits never form 90° pairs."""
    fields(recipe, "channels tolerance_deg axes")
    if not {"channels", "tolerance_deg"} <= recipe.keys():
        raise ValueError("MOT needs channels and an explicit tolerance_deg")
    tol = positive(recipe["tolerance_deg"], zero=True)
    if tol >= 90:
        raise ValueError("MOT tolerance_deg must be less than 90")
    axes = recipe.get(
        "axes",
        [
            {"id": "X", "direction": [1, 0, 0], "about": [0, 1, 0]},
            {"id": "Y", "direction": [0, 1, 0], "about": [0, 0, 1]},
            {"id": "Z", "direction": [0, 0, 1], "about": [1, 0, 0]},
        ],
    )
    if not isinstance(axes, list) or len(axes) != 3:
        raise ValueError("3D MOT needs three independent axes")
    req = {"axes": []}
    for row in axes:
        fields(row, "id direction about offsets_deg retro")
        direction = row["direction"]
        axis = {
            "id": row["id"],
            "direction": direction,
            "channels": deepcopy(recipe["channels"]),
            "retro": row.get("retro", True),
        }
        if "about" in row:
            offsets = row.get("offsets_deg", [tol / 2, -tol / 2, tol, -tol] if tol else [])
            if not isinstance(offsets, list):
                raise ValueError("offsets_deg needs an array")
            axis["alternatives"] = []
            for a in offsets:
                if type(a) not in (int, float) or not -180 <= a <= 180:
                    raise ValueError("invalid rotation offset")
                axis["alternatives"].append(_tilt(direction, row["about"], a))
        elif "offsets_deg" in row:
            raise ValueError("tilt offsets need about")
        req["axes"].append(axis)
    req["angles"] = [
        {"a": a["id"], "b": b["id"], "target_deg": 90, "tolerance_deg": tol}
        for a, b in combinations(axes, 2)
    ]
    return req


def extract(request):
    """Read explicit requirements, a MOT brief or a native Planner sample intent."""
    if isinstance(request, dict) and request.get("format") == "HKSOP/0.7":
        return requirements_from_document(request)
    fields(request, "requirements sample mot frame settings")
    if len({"requirements", "sample", "mot"} & request.keys()) != 1:
        raise ValueError("supply exactly one of requirements, sample, mot")
    if "sample" in request:
        return requirements_from_document(request["sample"])
    if "mot" in request:
        return _mot(request["mot"])
    return deepcopy(request["requirements"])


def sample(request):
    return document(extract(request))


def plan(request):
    return solve(extract(request), request.get("frame", {}), request.get("settings", {}))
