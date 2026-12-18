import json
import math
import unittest
from copy import deepcopy

from hksop.tools import decode, encode, run

from hksop_planner.intent import candidates, document, requirements_from_document


def pair():
    return {
        "axes": [
            {
                "id": "fixed",
                "direction": [1, 0, 0],
                "channels": [{"wavelength_nm": 399, "radius_mm": 6}],
            },
            {
                "id": "tilted",
                "direction": [0.02, 1, 0],
                "alternatives": [[0, 1, 0], [1, 1, 0]],
                "channels": [{"wavelength_nm": 556, "radius_mm": 5}],
            },
        ],
        "angles": [{"a": "fixed", "b": "tilted", "target_deg": 90, "tolerance_deg": 2}],
    }


class IntentTests(unittest.TestCase):
    def test_tunable_angles(self):
        requirements = pair()
        doc = document(requirements)
        self.assertEqual(doc["format"], "HKSOP/0.7")
        self.assertEqual(doc["mode"], "intent")
        self.assertEqual(run("validate", {"document": doc})["scope"], "syntax")
        self.assertEqual(requirements_from_document(json.loads(json.dumps(doc))), requirements)
        rows = list(candidates(requirements))
        self.assertEqual(len(rows), 2)
        exact, coarse = rows
        self.assertEqual(exact[0], 0)
        self.assertEqual(exact[2]["choices"]["tilted"], 1)
        self.assertGreater(coarse[0], 0)
        self.assertAlmostEqual(coarse[2]["angles"][0]["actual_deg"], 88.854237, places=5)
        self.assertAlmostEqual(math.hypot(*coarse[1]["tilted"]), 1)
        self.assertEqual(coarse[2]["hksop"]["scope"], "working_point_only")
        self.assertTrue(coarse[2]["hksop"]["accepted"])
        checks = coarse[2]["hksop"]["comparisons"]
        self.assertFalse(next(r["satisfied"] for r in checks if r["use"] == "target"))
        self.assertTrue(all(r["satisfied"] for r in checks if r["use"] == "accept"))
        self.assertEqual(len([r for r in checks if r["use"] == "accept"]), 2)
        json.dumps(rows, allow_nan=False)

    def test_replay_and_domain(self):
        doc = document(pair())
        _, _, report = next(candidates(pair()))
        for name, value in report["factors"].items():
            doc["factors"][name]["value"] = value
        proof = run("trace", {"document": doc})
        self.assertTrue(all(row["satisfied"] for row in proof["comparisons"]))
        doc["factors"]["pick_1_0"]["value"] = 1
        proof = run("trace", {"document": doc})
        self.assertTrue(
            any(not r["satisfied"] for r in proof["comparisons"] if r["use"] == "domain")
        )

    def test_coaxial_retro(self):
        r = pair()
        axis = r["axes"][0]
        axis["retro"] = True
        axis["channels"][0].update(
            power_mw=7,
            return_power_mw=4,
            stokes_mw=[0, 0, 7],
            return_stokes_mw=[0, 0, -4],
            freq_shift_mhz=-12.5,
        )
        axis["channels"].extend(r["axes"][1]["channels"])
        _, _, report = next(candidates({"axes": [axis]}))
        vectors = report["sample_vectors"]
        self.assertEqual(len(vectors), 4)
        self.assertEqual(vectors["Back_0_1"]["lambda"], 556)
        self.assertNotIn("power", vectors["Back_0_1"])
        self.assertEqual(vectors["In_0_0"]["power"], 7)
        self.assertEqual(vectors["Back_0_0"]["power"], 4)
        self.assertEqual(vectors["Back_0_0"]["s3"], -4)
        self.assertEqual(vectors["Back_0_0"]["freqShift"], -12.5)
        for v, fields in vectors.items():
            self.assertEqual(fields["kx"], -1 if v.startswith("Back") else 1)
            self.assertEqual([fields[k] for k in ("x", "y", "z")], [0, 0, 0])

    def test_joint_acceptance(self):
        req = pair()
        third = deepcopy(req["axes"][0])
        third.update(id="third", direction=[0, 1, 0])
        req["axes"].append(third)
        req["angles"].append({"a": "tilted", "b": "third", "target_deg": 45, "tolerance_deg": 1})
        self.assertEqual(list(candidates(req)), [])
        req["angles"] = req["angles"][1:]
        self.assertEqual(len(list(candidates(req))), 1)

    def test_angle_limit(self):
        req = pair()
        req["axes"][1].update(direction=[-1, 0, 0], alternatives=[[-1, 1e-9, 0]])
        req["angles"][0].update(target_deg=180, tolerance_deg=0)
        self.assertEqual(len(list(candidates(req))), 1)
        req["angles"][0].update(target_deg=170, tolerance_deg=10)
        self.assertEqual(len(list(candidates(req))), 2)

    def test_exact_hksop_transport(self):
        req = pair()
        req["angles"][0].update(target_deg=90.0, tolerance_deg=1.1)
        doc = document(req)
        transported = json.loads(encode(decode(encode(doc))))
        self.assertEqual(requirements_from_document(transported), req)

    def test_graph_edits_are_not_ignored(self):
        doc = document(pair())
        doc["constraints"].pop()
        with self.assertRaises(ValueError):
            requirements_from_document(doc)

    def test_radius_at_layout_resolution(self):
        req = pair()
        channel = req["axes"][0]["channels"][0]
        channel["radius_mm"] = 5e-8
        self.assertEqual(requirements_from_document(document(req)), req)
        channel["radius_mm"] = math.nextafter(5e-8, 0)
        with self.assertRaisesRegex(ValueError, "radius_mm must be at least"):
            document(req)

    def test_malformed_inputs(self):
        for bad in ({"axes": []}, {"axes": None}, dict(pair(), angles=None)):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                document(bad)
        for changes in [
            {"channels": []},
            {"retro": 1},
            {"id": "fixed"},
            {"alternatives": False},
            {"direction": [0, 0, 0]},
            {"direction": [0, 0, True]},
            {"direction": [math.nan, 0, 1]},
            {"uninterpreted": "demand"},
        ]:
            r = pair()
            r["axes"][1].update(changes)
            with self.subTest(axis=changes), self.assertRaises(ValueError):
                document(r)
        for changes in [
            {"radius_mm": 0},
            {"wavelength_nm": -1},
            {"power_mw": math.inf},
            {"stokes_mw": [1, 1, 1], "power_mw": 1},
            {"return_power_mw": 3},
            {"custom": 5},
        ]:
            r = pair()
            r["axes"][1]["channels"][0].update(changes)
            with self.subTest(channel=changes), self.assertRaises(ValueError):
                document(r)
        for changes in [
            {"a": "unknown"},
            {"a": "tilted"},
            {"target_deg": 190},
            {"tolerance_deg": -2},
        ]:
            r = pair()
            r["angles"][0].update(changes)
            with self.subTest(angle=changes), self.assertRaises(ValueError):
                document(r)
