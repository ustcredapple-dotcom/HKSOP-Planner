"""Local CLI. Only publish a Layer packet for a complete geometric candidate."""

import argparse
import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

from .planner import plan, sample


def _object(pairs):
    d = {}
    for k, v in pairs:
        if k in d:
            raise ValueError(f"duplicate key {k}")
        d[k] = v
    return d


def _read(name):
    text = sys.stdin.read() if name == "-" else Path(name).read_text(encoding="utf-8")
    return json.loads(text, object_pairs_hook=_object)


def _dump(doc):
    return json.dumps(doc, ensure_ascii=False, allow_nan=False, indent=2) + "\n"


def export(out, packet):
    path = Path(out)
    if path.exists() and (not path.is_dir() or any(path.iterdir())):
        raise ValueError("choose a new or empty output directory to avoid stale Layer artifacts")
    path.parent.mkdir(parents=True, exist_ok=True)
    files = {"sample.intent": packet["sample"], "plan": packet}
    if packet["status"] == "candidate":
        files["layer"] = packet["layer"]
        files["frame"] = packet["replay_frame"]
        files["sample.selected"] = packet["selected_sample"]
        for p in packet["layer"]["ports"]:
            files[p["id"] + ".intent"] = p["intent"]
            files[p["id"] + ".terminal"] = p["transfer"]["document"]
    with TemporaryDirectory(dir=path.parent) as tmp:
        for name, doc in files.items():
            (Path(tmp) / (name + ".json")).write_text(_dump(doc), encoding="utf-8")
        Path(tmp).rename(path)


def main(argv=None):
    parser = argparse.ArgumentParser(prog="hksop-planner")
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("mcp", help="run the optional stdio server")
    for cmd in ("sample", "plan"):
        p = sub.add_parser(cmd)
        p.add_argument("request", help="request JSON file, or - for stdin")
        if cmd == "plan":
            p.add_argument("--frame", help="standalone frame JSON if the request has none")
            p.add_argument("--out", help="new directory for native HKSOP files and Layer handoff")
    args = parser.parse_args(argv)
    try:
        if args.action == "mcp":
            from .server import serve

            serve()
            return 0
        req = _read(args.request)
        if args.action == "sample":
            print(_dump(sample(req)), end="")
            return 0
        if args.frame:
            if "frame" in req:
                raise ValueError("request already specifies a frame")
            if req.get("format") == "HKSOP/0.7":
                req = {"sample": req}
            req["frame"] = _read(args.frame)
        result = plan(req)
        if args.out:
            export(args.out, result)
            print(
                _dump(
                    {
                        "status": result["status"],
                        "reason": result.get("reason"),
                        "ports": len(result.get("layer", {}).get("ports", [])),
                        "directory": args.out,
                    }
                ),
                end="",
            )
        else:
            print(_dump(result), end="")
        return 0 if result["status"] == "candidate" else 2
    except (ValueError, KeyError, TypeError, ImportError, OverflowError, OSError) as exc:
        print(f"hksop-planner: {exc}", file=sys.stderr)
        return 1
