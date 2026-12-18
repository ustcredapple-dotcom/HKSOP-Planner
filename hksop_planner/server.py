"""Optional stdio tools for a host agent. Results stay in this server process."""

import json
from collections import OrderedDict
from hashlib import sha256
from typing import Any

from mcp.server.fastmcp import FastMCP

from .planner import plan, sample

server = FastMCP("HKSOP Planner")
_store = OrderedDict()


def _json(d):
    return json.dumps(d, allow_nan=False, ensure_ascii=False, separators=(",", ":"))


def _cache(doc):
    text = _json(doc)
    if len(text) > 4_000_000:
        raise ValueError("plan too large for MCP, use CLI")
    key = sha256(text.encode()).hexdigest()[:24]
    _store[key] = text
    _store.move_to_end(key)
    if len(_store) > 8:
        _store.popitem(last=False)
    return key


@server.tool()
def sample_intent(request: dict) -> dict[str, Any]:
    """Compile sample requirements to native HKSOP/0.7. Supply requirements.axes
    with id, direction [x,y,z] into origin, optional alternatives and retro, and
    channels [{wavelength_nm,radius_mm}]. Optional requirements.angles rows have
    a,b,target_deg,tolerance_deg. Or supply mot {channels,tolerance_deg} for three
    retro axes. For full graph read result at pointer '' with read_plan."""
    doc = sample(request)
    return {
        "result_id": _cache(doc),
        "format": doc["format"],
        "vectors": list(doc["vectors"]),
        "constraints": doc["constraints"],
    }


@server.tool()
def plan_frame(request: dict) -> dict[str, Any]:
    """Plan sample requirements through terminal adapters. Same input as sample_intent,
    or sample=<canonical sample graph>. Optional frame.boards each need id, center_mm,
    normal, u (signed Cartesian), size_mm [w,d,t], sides [front and/or back].
    Declare grid {thread:M6,pitch_mm:25,edge_mm:12.5} on standard fixed boards.
    Without boards, design from stock with widths and depths divisible by 25.
    Frame posts have diameter >=38 mm. Register every known frame.obstacles entry,
    kind box (id,min_mm,max_mm) or coil (id,center_mm,axis,inner_radius_mm,
    outer_radius_mm,thickness_mm). Read /layer or /layer/ports/0/intent with read_plan."""
    result = plan(request)
    ports = result.get("layer", {}).get("ports", [])
    return {
        "result_id": _cache(result),
        "status": result["status"],
        "reason": result.get("reason"),
        "diagnostics": result["diagnostics"],
        "angles": result.get("selection", {}).get("angles", []),
        "frame_mode": result["frame_mode"],
        "engineering_standard": result["engineering_standard"],
        "support_count": len(result.get("layer", {}).get("supports", [])),
        "grid_unconfirmed": result.get("layer", {}).get("grid_unconfirmed", []),
        "pending": result.get("pending", []),
        "ports": [
            {
                k: p[k]
                for k in (
                    "id",
                    "axis",
                    "board_id",
                    "side",
                    "local_mm",
                    "local_direction",
                    "to_sample",
                )
            }
            for p in ports
        ],
        "adapters": [
            {k: a[k] for k in ("id", "kind", "board_id", "side", "center_mm")}
            for a in result.get("adapters", [])
        ],
    }


@server.tool()
def read_plan(result_id: str, pointer: str = "", offset: int = 0) -> dict[str, Any]:
    """Return up to 12000 characters of JSON at a JSON Pointer in one of the last
    eight results. Continue with next_offset until null. No filesystem access."""
    if result_id not in _store:
        raise ValueError("result not found in this process")
    item = json.loads(_store[result_id])
    if pointer:
        if not pointer.startswith("/"):
            raise ValueError("invalid pointer")
        for part in pointer[1:].split("/"):
            key = part.replace("~1", "/").replace("~0", "~")
            if isinstance(item, dict) and key in item:
                item = item[key]
            elif isinstance(item, list) and key.isdecimal() and int(key) < len(item):
                item = item[int(key)]
            else:
                raise ValueError("unknown pointer")
    text = _json(item)
    if offset < 0 or offset > len(text):
        raise ValueError("offset outside result")
    end = offset + 12000
    return {"text": text[offset:end], "next_offset": end if end < len(text) else None}


def serve():
    server.run(transport="stdio")
