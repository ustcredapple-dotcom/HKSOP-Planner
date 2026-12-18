import json
import unittest
from pathlib import Path

from hksop_planner.geometry import Board
from hksop_planner.grid import anchors, counts, hole, physical_key, standard
from hksop_planner.planner import plan


def example(name="oblique"):
    path = Path(__file__).resolve().parents[1] / "examples" / (name + ".json")
    return json.loads(path.read_text(encoding="utf-8"))


class GridTest(unittest.TestCase):
    def test_square_grid_and_opposite_face(self):
        board = Board.from_dict(example()["frame"]["boards"][1])
        front, back = board.faces()
        self.assertEqual(counts(front), (10, 10))
        self.assertEqual(hole(front, (0, 0)), (-112.5, -112.5, 0))
        self.assertEqual(hole(front, (9, 9)), (112.5, 112.5, 0))
        self.assertEqual(physical_key(front, (3, 1)), physical_key(back, (3, 8)))
        for key in ([-1, 0], [1, 10], [True, 0], [0.0, 0], [0]):
            with self.subTest(key=key), self.assertRaises(ValueError):
                hole(back, key)

    def test_base_area_and_independent_ray(self):
        front = Board.from_dict(example()["frame"]["boards"][0]).faces()[0]
        self.assertEqual(len(anchors(front, (0, 0, 0), 16)), 4)
        self.assertEqual(anchors(front, (0, 0, 0), 12), [])
        result = plan(example())
        self.assertEqual(result["layer"]["grid_unconfirmed"], [])
        for a in result["adapters"]:
            self.assertEqual(a["thread"], "M6")
            self.assertNotEqual(a["center_mm"], a["hole_mm"])
            for coord, mount in zip(a["hole_local_mm"], a["mount_local_mm"]):
                self.assertLessEqual(abs(coord - mount), 13)
        self.assertEqual(result["adapters"][0]["center_mm"][0], 0)

    def test_unknown_grid_preserves_original_and_does_not_create_holes(self):
        req = example()
        upper = req["frame"]["boards"][1]
        upper.pop("grid")
        upper["size_mm"] = [240, 240, 14]
        result = plan(req)
        self.assertEqual(result["layer"]["grid_unconfirmed"], ["upper"])
        self.assertIn("existing_board_grid", result["pending"])
        self.assertIsNone(result["adapters"][1]["hole_ij"])
        self.assertNotIn("grid", result["replay_frame"]["boards"][1])
        self.assertEqual(list(result["layer"]["boards"][1]["size_mm"]), [240, 240, 14])

    def test_standard_is_not_configurable_downwards(self):
        for delta in ({"thread": "M4"}, {"pitch_mm": 12.5}, {"edge_mm": 0}):
            for kind in ("boards", "stock"):
                req = example() if kind == "boards" else example("auto-mot")
                req["frame"][kind][0]["grid"] = standard() | delta
                with self.subTest(kind=kind, delta=delta), self.assertRaises(ValueError):
                    plan(req)
        req = example("auto-mot")
        req["frame"]["stock"][0]["size_mm"][0] = 180
        with self.assertRaisesRegex(ValueError, "divisible by 25"):
            plan(req)
        for diameter in (37.99, 0, -38, True, float("nan")):
            req = example("auto-mot")
            req["settings"]["support_diameter_mm"] = diameter
            with self.subTest(diameter=diameter), self.assertRaises(ValueError):
                plan(req)

    def test_automatic_supports_and_replay(self):
        req = example("auto-mot")
        result = plan(req)
        layer = result["layer"]
        self.assertEqual(len(layer["supports"]), len(layer["boards"]) * 4)
        for b in layer["boards"]:
            self.assertEqual(b["grid"], standard())
        for p in layer["supports"]:
            self.assertEqual(p["diameter_mm"], 38)
            self.assertEqual(p["length_mm"], 50)
        for face in layer["faces"]:
            self.assertEqual(face["grid"]["count_uv"], (8, 6))
        req["frame"] = json.loads(json.dumps(result["replay_frame"]))
        replay = plan(req)
        self.assertEqual(replay["layer"]["supports"], layer["supports"])
        req["frame"]["supports"][0]["diameter_mm"] = 25
        with self.assertRaises(ValueError):
            plan(req)

    def test_oversize_posts_have_larger_envelopes(self):
        req = example()
        req.pop("frame")
        req["settings"] = {"support_diameter_mm": 40, "support_length_mm": 75}
        result = plan(req)
        for post in result["layer"]["supports"]:
            lo, hi = post["envelope_mm"]
            for got, expected in zip(sorted(b - a for a, b in zip(lo, hi)), (40, 40, 75)):
                self.assertAlmostEqual(got, expected)
