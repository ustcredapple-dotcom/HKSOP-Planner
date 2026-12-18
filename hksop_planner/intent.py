"""Compile sample requirements to a native HKSOP/0.7 intent and replay design choices.

HKSOP 1.2's tune operation requires a calibrated RF map. Mechanical alternatives
are discrete design factors. Their joint acceptance is checked with trace at
each proposed setting. This is not an RF or continuous-coverage certificate.
"""

from copy import deepcopy
from fractions import Fraction
from itertools import product
from math import atan2, cos, degrees, fsum, hypot, isfinite, prod, radians

from hksop.tools import decode, encode, run

from .geometry import MIN_BEAM_RADIUS_MM

_K = ("kx", "ky", "kz")
_UNITS = {
    "x": "mm",
    "y": "mm",
    "z": "mm",
    "kx": "1",
    "ky": "1",
    "kz": "1",
    "radius": "mm",
    "power": "mW",
    "freqShift": "MHz",
    "s1": "mW",
    "s2": "mW",
    "s3": "mW",
    "lambda": "nm",
}
_LIMIT = 65_536


def _keys(row, required, optional=()):
    if not isinstance(row, dict) or any(not isinstance(k, str) for k in row):
        raise ValueError("expected an object")
    missing, extra = set(required) - row.keys(), row.keys() - set(required) - set(optional)
    if missing or extra:
        raise ValueError(f"missing {sorted(missing)}, unsupported {sorted(extra)}")


def _number(value, name):
    if (
        type(value) not in (float, int)
        or (type(value) is int and value.bit_length() > 1023)
        or not isfinite(value)
    ):
        raise ValueError(f"{name} must be a finite number")
    return value


def _triple(values, name):
    if not isinstance(values, list) or len(values) != 3:
        raise ValueError(f"{name} must contain three numbers")
    return [_number(v, name) for v in values]


def _normal(direction):
    v = _triple(direction, "direction")
    scale = max(map(abs, v))
    if scale == 0:
        raise ValueError("invalid direction length")
    scaled = [x / scale for x in v]
    length = hypot(*scaled)
    return [x / length for x in scaled]


def _channel(channel, retro):
    optional = ["power_mw", "freq_shift_mhz", "stokes_mw"]
    if retro:
        optional += ["return_power_mw", "return_stokes_mw"]
    _keys(channel, ["wavelength_nm", "radius_mm"], optional)
    for key in channel:
        if key.endswith("stokes_mw"):
            power = channel.get(key.replace("stokes_mw", "power_mw"))
            if power is None or hypot(*_triple(channel[key], key)) > _number(power, key):
                raise ValueError(f"{key} requires sufficient power_mw")
            continue
        val = _number(channel[key], key)
        if key == "radius_mm" and val < MIN_BEAM_RADIUS_MM:
            raise ValueError(
                f"radius_mm must be at least {MIN_BEAM_RADIUS_MM:g} mm for Layer layout"
            )
        if key != "freq_shift_mhz" and val <= 0:
            raise ValueError(f"{key} must be positive")
    if channel.get("return_power_mw", 0) > channel.get("power_mw", float("inf")):
        raise ValueError("passive return cannot exceed incident power")


def _directions(requirements):
    _keys(requirements, ["axes"], ["angles"])
    axes = requirements["axes"]
    if not isinstance(axes, list) or not axes:
        raise ValueError("provide at least one axis")
    directions = {}
    for axis in axes:
        _keys(axis, ["id", "direction", "channels"], ["alternatives", "retro"])
        name, retro = axis["id"], axis.get("retro", False)
        if not isinstance(name, str) or not name.strip() or name in directions:
            raise ValueError("each axis needs a unique, nonempty ID")
        if type(retro) is not bool:
            raise ValueError("retro must be boolean")
        extra = axis.get("alternatives", [])
        if not isinstance(extra, list) or len(extra) >= _LIMIT:
            raise ValueError(f"alternatives must be an array with fewer than {_LIMIT} entries")
        directions[name] = [_normal(d) for d in [axis["direction"], *extra]]
        if not isinstance(axis["channels"], list) or not axis["channels"]:
            raise ValueError("an axis must have at least one channel")
        for channel in axis["channels"]:
            _channel(channel, retro)
    if prod(map(len, directions.values())) > _LIMIT:
        raise ValueError(f"more than {_LIMIT} joint direction choices, narrow the grid")
    angles = requirements.get("angles", [])
    if not isinstance(angles, list) or any(not isinstance(a, dict) for a in angles):
        raise ValueError("angles must be an array of objects")
    for rule in angles:
        _keys(rule, ["a", "b", "target_deg", "tolerance_deg"])
        if (
            not all(isinstance(rule[k], str) and rule[k] in directions for k in ("a", "b"))
            or rule["a"] == rule["b"]
        ):
            raise ValueError("angle needs two distinct, known axes")
        for key in ("target_deg", "tolerance_deg"):
            if not 0 <= _number(rule[key], key) <= 180:
                raise ValueError(f"{key} must be in [0,180]")
    return directions


def _sum(terms):
    # Balanced sums keep expression depth bounded for large direction grids.
    terms = list(terms)
    while len(terms) > 1:
        terms = [["+", x, y] for x, y in zip(terms[::2], terms[1::2])] + (
            terms[-1:] if len(terms) % 2 else []
        )
    return terms[0]


def _field(channel, returning):
    fields = {
        "x": 0,
        "y": 0,
        "z": 0,
        "lambda": channel["wavelength_nm"],
        "radius": channel["radius_mm"],
    }
    prefix = "return_" if returning else ""
    if prefix + "power_mw" in channel:
        fields["power"] = channel[prefix + "power_mw"]
    if prefix + "stokes_mw" in channel:
        fields.update(zip(("s1", "s2", "s3"), channel[prefix + "stokes_mw"], strict=True))
    if "freq_shift_mhz" in channel:
        fields["freqShift"] = channel["freq_shift_mhz"]
    return fields


def _graph(requirements, directions):
    vectors, factors, expr, rules, first = {}, {}, {}, [], {}
    for i, axis in enumerate(requirements["axes"]):
        name = axis["id"]
        options = directions[name]
        picks = [f"pick_{i}_{j}" for j in range(len(options))]
        for j, key in enumerate(picks):
            factors[key] = {"unit": "1", "role": "design", "choices": [0, 1], "value": int(j == 0)}
        rules.append(
            {
                "use": "domain",
                "lhs": _sum("@" + p for p in picks),
                "cmp": "==",
                "rhs": 1,
                "source": f"one direction for {name}",
            }
        )
        components = [_sum(["*", "@" + p, d[n]] for p, d in zip(picks, options)) for n in range(3)]
        first[name] = f"In_{i}_0"
        for j, channel in enumerate(axis["channels"]):
            for returning in range(1 + axis.get("retro", False)):
                port = ("Back" if returning else "In") + f"_{i}_{j}"
                vectors[port] = {"frame": "sample", "anchor": "origin", "note": name}
                fields = _field(channel, returning)
                fields.update({k: ["neg", t] if returning else t for k, t in zip(_K, components)})
                expr.update({f"{port}.{k}": value for k, value in fields.items()})
    for i, a in enumerate(requirements.get("angles", [])):
        left, right = first[a["a"]], first[a["b"]]
        dot = _sum(["*", left + "." + k, right + "." + k] for k in _K)
        t, tol = a["target_deg"], a["tolerance_deg"]
        # cos is decreasing on [0, 180]. Separate bounds support arbitrary
        # targets, including non-symmetric cosine intervals near parallel rays.
        for use, cmp, angle in (
            ("target", "==", t),
            ("accept", ">=", min(180, t + tol)),
            ("accept", "<=", max(0, t - tol)),
        ):
            rules.append(
                {
                    "use": use,
                    "lhs": dot,
                    "cmp": cmp,
                    "rhs": cos(radians(angle)),
                    "tol": 2e-15,
                    "source": f"angle[{i}] {angle:g} deg",
                }
            )
    return {
        "format": "HKSOP/0.7",
        "id": "Sample",
        "mode": "intent",
        "root": "Demand",
        "factors": factors,
        "vectors": vectors,
        "constraints": rules,
        "units": _UNITS.copy(),
        "maps": {"Demand": {"op": "expr", "in": [], "out": list(vectors), "expr": expr}},
        "meta": {"sample_requirements": deepcopy(requirements)},
    }


def document(requirements: dict) -> dict:
    """Compile the standards-compatible demand graph. All positions are in mm."""
    doc = _graph(requirements, _directions(requirements))
    run("validate", {"document": doc})
    return doc


def _decimal(value):
    """Undo HKSOP's exact decimal transport for a Planner-generated JSON input."""
    if isinstance(value, Fraction):
        return float(value)
    if isinstance(value, dict):
        return {k: _decimal(v) for k, v in value.items()}
    if isinstance(value, list):
        return [_decimal(v) for v in value]
    return value


def requirements_from_document(doc: dict) -> dict:
    """Only invert our sample profile, never silently discard graph edits."""
    if (
        not isinstance(doc, dict)
        or not isinstance(doc.get("meta"), dict)
        or "sample_requirements" not in doc["meta"]
    ):
        raise ValueError("expected a Planner sample intent with sample_requirements")
    run("validate", {"document": doc})
    canonical = decode(encode(doc))
    req = _decimal(canonical["meta"]["sample_requirements"])
    if decode(encode(document(req))) != canonical:
        raise ValueError("unexpected sample graph, regenerate it from the edited requirements")
    return req


def _angles(requirements, selected):
    rows = []
    for rule in requirements.get("angles", []):
        u, v = selected[rule["a"]], selected[rule["b"]]
        cross = [u[i - 2] * v[i - 1] - u[i - 1] * v[i - 2] for i in range(3)]
        angle = degrees(atan2(hypot(*cross), fsum(x * y for x, y in zip(u, v))))
        delta = angle - rule["target_deg"]
        # An angular check avoids the loss of resolution of cos near 0 and 180.
        if abs(delta) > rule["tolerance_deg"] + 1e-12:
            return None
        rows.append(dict(rule, actual_deg=angle, residual_deg=delta))
    return rows


def candidates(requirements: dict):
    """Yield joint assignments by increasing total angular error in degrees."""
    directions = _directions(requirements)
    graph = _graph(requirements, directions)
    names = list(directions)
    options = [range(len(d)) for d in directions.values()]
    feasible = []
    for idx in product(*options):
        selected = {k: directions[k][j] for k, j in zip(names, idx)}
        rows = _angles(requirements, selected)
        if rows is not None:
            feasible.append((fsum(abs(r["residual_deg"]) for r in rows), idx))
    for score, idx in sorted(feasible):
        picks = {
            f"pick_{i}_{j}": int(choice == j) for i, choice in enumerate(idx) for j in options[i]
        }
        for key, value in picks.items():
            graph["factors"][key]["value"] = value
        proof = run("trace", {"document": graph})
        if proof.get("state") == "unknown":
            raise ValueError("sample trace unavailable: " + proof["reason"])
        checks = [dict(row, residual=float(row["residual"])) for row in proof["comparisons"]]
        if not all(r["satisfied"] for r in checks if r["use"] != "target"):
            continue
        vectors = {
            v: {k: float(x) for k, x in fields.items()} for v, fields in proof["outputs"].items()
        }
        selected = {k: [vectors[f"In_{i}_0"][field] for field in _K] for i, k in enumerate(names)}
        yield (
            score,
            selected,
            {
                "angles": _angles(requirements, selected),
                "choices": dict(zip(names, idx)),
                "factors": picks,
                "sample_vectors": vectors,
                "hksop": {
                    "action": "trace",
                    "scope": proof["scope"],
                    "accepted": True,
                    "comparisons": checks,
                },
            },
        )
