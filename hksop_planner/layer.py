"""Export one native output-only Layer intent per physical input to an adapter.

The adapter is a virtual receiver as seen by a board layout. The HKSOP vector
remains in centered, right-handed face coordinates. Only the receiver uses
the lower left corner of the same face, including on the back of a plate.
"""

from copy import deepcopy

from hksop.tools import run

from .geometry import MIN_BEAM_RADIUS_MM, vec

_ANGLES = {(1, 0, 0): 0, (0, 1, 0): 90, (-1, 0, 0): 180, (0, -1, 0): 270}


def _intent(port, index):
    """Keep the upstream graph open. Ordered output assertions bind its replacement."""
    x, y, z = port["local_mm"]
    kx, ky, kz = port["local_direction"]
    vectors = {}
    for i, channel in enumerate(port["channels"], 1):
        # The geometric model treats each beam as a constant-radius cylinder.
        # Sample powers and polarization still need an adapter transfer model.
        vectors[f"O{i}"] = {
            "frame": f"{port['board_id']}:{port['side']}",
            "anchor": port["id"],
            "v": {
                "x": x,
                "y": y,
                "z": z,
                "kx": kx,
                "ky": ky,
                "kz": kz,
                "lambda": channel["wavelength_nm"],
                "radius": channel["radius_mm"],
            },
        }
    doc = {
        "format": "HKSOP/0.7",
        "mode": "intent",
        "id": f"Layer_{index}",
        "root": "Layer",
        "vectors": vectors,
        "units": {
            "x": "mm",
            "y": "mm",
            "z": "mm",
            "kx": "1",
            "ky": "1",
            "kz": "1",
            "lambda": "nm",
            "radius": "mm",
        },
        "maps": {"Layer": {"op": "unknown", "in": [], "out": list(vectors)}},
        "meta": {
            "axis": port["axis"],
            "port": port["id"],
            "origin": "face_center",
            "radius_model": "constant_envelope",
        },
    }
    run("validate", {"document": doc})
    return doc


def handoff(ports: list[dict]) -> dict:
    """Build a Layer-1 packet without solving a layout.

    channels stores the original sample goals in Layer output order. Connect
    the final planar edge to endpoint, using radius_mm for clearance. Embed
    receiver in the face's layout with board_mm taken from size_mm. Its 2r
    square is an interface reservation, not a mechanical footprint.
    """
    rows = []
    seen = set()
    for index, port in enumerate(deepcopy(ports), 1):
        pid = port["id"]
        if (
            not isinstance(pid, str)
            or not pid.strip()
            or not pid.isprintable()
            or "." in pid
            or pid in seen
        ):
            raise ValueError("expected unique printable dot-free port IDs")
        seen.add(pid)
        if port["side"] not in ("front", "back"):
            raise ValueError("invalid face")
        direction = vec(port["local_direction"])
        if direction not in _ANGLES:
            raise ValueError("Layer direction must be ±u or ±v")
        width, depth, _ = vec([*port["size_mm"], 0])
        u, v, h = vec(port["local_mm"])
        if not port["channels"]:
            raise ValueError("port has no channels")
        radii = []
        for channel in port["channels"]:
            radius, wavelength, _ = vec([channel["radius_mm"], channel["wavelength_nm"], 0])
            if radius < MIN_BEAM_RADIUS_MM or wavelength <= 0:
                raise ValueError("invalid wavelength or receiver below layout resolution")
            radii.append(radius)
        radius = max(radii)
        if h <= 0 or min(width / 2 - abs(u), depth / 2 - abs(v)) < radius - 1e-9:
            raise ValueError("receiver extends outside the usable face")
        receiver = {
            "id": pid,
            "kind": "virtual_receiver",
            "center_mm": [width / 2 + u, depth / 2 + v],
            "size_mm": [2 * radius, 2 * radius],
            "ports": {"entry": {"offset_mm": [0, 0], "angle_deg": _ANGLES[direction]}},
        }
        rows.append(
            {
                **port,
                "intent": _intent(port, index),
                "receiver": receiver,
                "endpoint": f"{pid}.entry",
                "radius_mm": radius,
            }
        )
    return {"format": "HKSOP-Planner/Layer-1", "ports": rows}
