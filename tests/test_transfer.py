import json
import unittest

from hksop.tools import run

from hksop_planner.geometry import scale, unit
from hksop_planner.layer import handoff
from hksop_planner.transfer import transfer


def folded():
    # A face on the underside. Local +u points to global +y. Local +v points to +x.
    incident = [0, 1, 0]
    k = [0.8, 0, 0.6]
    port = handoff(
        [
            {
                "id": "P1",
                "axis": "tilt",
                "board_id": "upper",
                "side": "back",
                "size_mm": [200, 200],
                "local_mm": [0, 10, 50],
                "local_direction": [1, 0, 0],
                "channels": [
                    {"wavelength_nm": 399, "radius_mm": 6, "power_mw": 5},
                    {"wavelength_nm": 556, "radius_mm": 5},
                ],
            }
        ]
    )["ports"][0]
    port.update(
        face={"u": [0, 1, 0], "v": [1, 0, 0], "n": [0, 0, -1], "center": [-90, -50, -10]},
        position_mm=[-80, -50, -60],
        direction=incident,
        return_adapter="R1",
        to_sample=["In_0_0", "In_0_1"],
        from_return=["Back_0_0", "Back_0_1"],
    )
    adapters = [
        {
            "id": "P1",
            "kind": "fold",
            "center_mm": [-80, 0, -60],
            "input_direction": incident,
            "normal": unit([0.8, -1, 0.6]),
            "output_direction": k,
        },
        {
            "id": "R1",
            "kind": "retro",
            "center_mm": scale(k, 150),
            "input_direction": k,
            "normal": scale(k, -1),
            "output_direction": scale(k, -1),
        },
    ]
    return port, adapters


class TransferTests(unittest.TestCase):
    def test_fold_and_retro_replay(self):
        port, adapters = folded()
        result = json.loads(json.dumps(transfer(port, adapters), allow_nan=False))
        doc = result["document"]
        proof = run("trace", {"document": doc})
        self.assertTrue(all(row["satisfied"] for row in proof["comparisons"]))
        self.assertEqual(result["verification"]["checks"], len(proof["comparisons"]))
        self.assertEqual(list(proof["outputs"]), port["from_return"])
        visits = result["verification"]["sample_vectors"]
        self.assertEqual(len(visits), 4)
        self.assertEqual(visits["In_0_1"]["lambda"], 556)
        self.assertEqual(visits["Back_0_0"]["radius"], 6)
        self.assertAlmostEqual(visits["In_0_0"]["kx"], 0.8)
        self.assertAlmostEqual(visits["Back_0_0"]["kz"], -0.6)
        self.assertNotIn("power", visits["In_0_0"])
        # A changed boundary condition must affect the actual output of the graph.
        doc["vectors"]["O1"]["v"]["y"] += 2
        replay = run("trace", {"document": doc})
        self.assertAlmostEqual(float(replay["outputs"]["Back_0_0"]["x"]), 2)
        self.assertFalse(all(r["satisfied"] for r in replay["comparisons"]))

    def test_straight(self):
        port, _ = folded()
        del port["return_adapter"], port["from_return"]
        port["face"]["center"] = [-10, -100, 50]
        port["position_mm"] = [0, -100, 0]
        feed = {
            "id": "P1",
            "kind": "straight",
            "center_mm": [0, -50, 0],
            "input_direction": [0, 1, 0],
            "output_direction": [0, 1, 0],
        }
        result = transfer(port, [feed])
        self.assertTrue(result["verification"]["accepted"])
        self.assertNotIn("Fold", result["document"]["maps"])
        self.assertEqual(result["document"]["maps"]["Terminal"]["out"], port["to_sample"])

    def test_reject_wrong_pose_or_mirror(self):
        port, adapters = folded()
        port["face"]["center"][0] += 0.01
        with self.assertRaisesRegex(ValueError, "trace missed"):
            transfer(port, adapters)
        for i in range(2):
            port, adapters = folded()
            adapters[i]["normal"] = [1, 0, 0]
            with self.assertRaisesRegex(ValueError, "trace missed"):
                transfer(port, adapters)
