import json
import math
import unittest
from copy import deepcopy
from pathlib import Path

from hksop.tools import run

from hksop_planner.geometry import Board, dot, scale, sub
from hksop_planner.planner import plan, sample


def example(name="oblique"):
    return json.loads(
        (Path(__file__).resolve().parents[1] / "examples" / (name + ".json")).read_text()
    )


class Integration(unittest.TestCase):
    def test_oblique(self):
        req = example()
        original = deepcopy(req)
        r = plan(req)
        self.assertEqual(req, original)
        self.assertEqual(r["status"], "candidate")
        feed, retro = r["adapters"]
        self.assertEqual((feed["board_id"], feed["side"]), ("lower", "front"))
        self.assertAlmostEqual(feed["overhang_mm"], 100)
        self.assertEqual((retro["board_id"], retro["side"]), ("upper", "back"))
        self.assertEqual([a["kind"] for a in (feed, retro)], ["fold", "retro"])
        (port,) = r["layer"]["ports"]
        self.assertEqual(port["local_direction"], (1, 0, 0))
        self.assertAlmostEqual(port["receiver"]["center_mm"][0], 355)
        self.assertEqual(len(port["intent"]["vectors"]), 2)
        self.assertEqual(len(r["selection"]["sample_vectors"]), 4)
        for a in feed, retro:
            direction, n = a["input_direction"], a["normal"]
            reflected = sub(direction, scale(n, 2 * dot(n, direction)))
            self.assertLess(math.dist(reflected, a["output_direction"]), 1e-9)
        self.assertTrue(port["transfer"]["verification"]["accepted"])
        trace = run("trace", {"document": port["transfer"]["document"]})
        self.assertTrue(all(row["satisfied"] for row in trace["comparisons"]))
        self.assertEqual(r, plan({"sample": sample(req), "frame": req["frame"]}))

    def test_references_follow_translation(self):
        req = example()
        expected = plan(req)
        delta = [71, 100, -15]
        frame = req["frame"]
        for row, field in [(frame, "sample_origin_mm")] + [
            (b, "center_mm") for b in frame["boards"]
        ]:
            row[field] = [x + d for x, d in zip(row[field], delta)]
        self.assertEqual(plan(req)["adapters"], expected["adapters"])

    def test_missing_resources_are_not_invented(self):
        for missing in ("back", "overhang", "diameter", "ray", "mount"):
            req = example()
            f = req["frame"]
            if missing == "back":
                f["boards"][1]["sides"] = ["front"]
            if missing == "overhang":
                f["mounts"]["lower"]["max_overhang_mm"] = 90
            if missing == "diameter":
                req["settings"] = {"clear_radius_mm": 8}
            if missing == "ray":
                # Beam center clears this obstacle by 4 mm, edge does not.
                f["obstacles"] = [
                    {
                        "id": "post",
                        "kind": "box",
                        "min_mm": [754, 930, 340],
                        "max_mm": [770, 940, 360],
                    }
                ]
            if missing == "mount":
                f["obstacles"] = [
                    {
                        "id": "wire",
                        "kind": "box",
                        "min_mm": [746, 612, 577],
                        "max_mm": [755, 625, 587],
                    }
                ]
            with self.subTest(missing=missing):
                result = plan(req)
                self.assertEqual(result["status"], "unknown")
                self.assertNotIn("layer", result)

    def test_auto_from_coil(self):
        req = example("auto-mot")
        result = plan(req)
        self.assertEqual(result["frame_mode"], "synthesized")
        self.assertGreater(result["diagnostics"]["rejected"]["obstacle:offset_coil"], 0)
        self.assertEqual(
            [round(a["actual_deg"]) for a in result["selection"]["angles"]], [90, 82, 90]
        )
        self.assertEqual(len(result["layer"]["ports"]), 3)
        boxes = []
        for b in result["layer"]["boards"]:
            board = Board.from_dict(b)
            self.assertFalse(any(board.box.intersects(box) for box in boxes))
            boxes.append(board.box)
        for p in result["layer"]["ports"]:
            self.assertTrue(p["transfer"]["verification"]["accepted"])
            self.assertEqual(p["local_direction"][2], 0)
            self.assertEqual(sum(map(abs, p["local_direction"])), 1)
        req["mot"]["tolerance_deg"] = 0
        self.assertEqual(plan(req)["status"], "unknown")
        req["frame"].pop("obstacles")
        self.assertEqual(plan(req)["total_error_deg"], 0)

    def test_vertical_stock_and_finite_budget(self):
        req = example()
        req["frame"] = {
            "stock": [{"normals": [[1, 0, 0]], "size_mm": [200, 150, 12], "sides": ["back"]}]
        }
        result = plan(req)
        self.assertEqual(result["status"], "candidate")
        for board in result["layer"]["boards"]:
            self.assertEqual(list(board["normal"]), [1, 0, 0])
            self.assertEqual(list(board["sides"]), ["back"])
        req["settings"] = {"budget": 1}
        result = plan(req)
        self.assertEqual(result["reason"], "budget")
        self.assertNotIn("layer", result)

    def test_joint_contention(self):
        req = example()
        axes = req["requirements"]["axes"]
        axes[0]["retro"] = False
        axes.append(dict(axes[0], id="other"))
        result = plan(req)
        self.assertEqual(result["status"], "unknown")
        self.assertIn("shared_space:P1", result["diagnostics"]["rejected"])

    def test_invalid_inputs(self):
        for bad in (
            {"unknown": 1},
            {"boards": {}},
            {"obstacles": [{"id": "coil", "kind": "unknown"}]},
            {"mounts": {"phantom": {}}},
            {"stock": []},
            {"sample_origin_mm": [1, 2]},
        ):
            with self.subTest(frame=bad), self.assertRaises(ValueError):
                plan(dict(example(), frame=bad))
        with self.assertRaises(ValueError):
            plan({"mot": {"channels": []}})

    def test_fixed_solid_overlap(self):
        req = example()
        req["frame"]["obstacles"] = [
            {
                "id": "coil",
                "kind": "coil",
                "axis": [0, 0, 1],
                "center_mm": [1050, 1263.35, 87],
                "inner_radius_mm": 16,
                "outer_radius_mm": 38,
                "thickness_mm": 8,
            }
        ]
        with self.assertRaisesRegex(ValueError, "overlaps obstacle coil"):
            plan(req)
        req["frame"]["obstacles"][0]["center_mm"][2] = 98
        self.assertEqual(plan(req)["status"], "candidate")

    def test_reuse_synthesized_plates(self):
        req = example("auto-mot")
        result = plan(req)
        del req["frame"]["stock"]
        req["frame"]["boards"] = result["layer"]["boards"]
        replay = plan(req)
        self.assertEqual(replay["frame_mode"], "fixed")
        self.assertEqual(replay["total_error_deg"], result["total_error_deg"])
