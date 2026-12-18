import json
import unittest

from hksop.tools import run

from hksop_planner.layer import handoff


def port(**kwargs):
    base = {
        "id": "P1",
        "axis": "slant",
        "board_id": "plate",
        "side": "back",
        "size_mm": [400, 240],
        "local_mm": [50, -20, 62.5],
        "local_direction": [1, 0, 0],
        "channels": [
            {"wavelength_nm": 399, "radius_mm": 6, "power_mw": 3, "stokes_mw": [0, 0, 3]},
            {"wavelength_nm": 556, "radius_mm": 5, "return_power_mw": 1},
        ],
    }
    return {**base, **kwargs}


class LayerTests(unittest.TestCase):
    def test_native_layer_intent(self):
        original = port()
        packet = json.loads(json.dumps(handoff([original])))
        self.assertEqual(packet["format"], "HKSOP-Planner/Layer-1")
        (row,) = packet["ports"]
        doc = row["intent"]
        self.assertEqual(run("validate", {"document": doc})["order"], ["Layer"])
        self.assertEqual(doc["maps"]["Layer"]["out"], ["O1", "O2"])
        self.assertEqual(doc["vectors"]["O1"]["anchor"], "P1")
        self.assertEqual(doc["vectors"]["O1"]["frame"], "plate:back")
        self.assertEqual(
            doc["vectors"]["O1"]["v"],
            {
                "x": 50,
                "y": -20,
                "z": 62.5,
                "kx": 1,
                "ky": 0,
                "kz": 0,
                "lambda": 399,
                "radius": 6,
            },
        )
        self.assertEqual(doc["vectors"]["O2"]["v"]["lambda"], 556)
        self.assertEqual(row["channels"], original["channels"])
        self.assertEqual(original, port())

    def test_receiver_plugs_into_native_layout(self):
        for du, dv in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            with self.subTest(du=du, dv=dv):
                (row,) = handoff([port(local_direction=[du, dv, 0])])["ports"]
                self.assertEqual(row["receiver"]["center_mm"], [250, 100])
                self.assertEqual(row["radius_mm"], 6)
                result = run(
                    "layout",
                    {
                        "board_mm": row["size_mm"],
                        "nodes": [
                            {
                                "id": "S",
                                "kind": "source",
                                "size_mm": [20, 20],
                                "center_mm": [250 - 50 * du, 100 - 50 * dv],
                            },
                            row["receiver"],
                        ],
                        "edges": [
                            {
                                "from": "S",
                                "to": row["endpoint"],
                                "length_mm": 50,
                                "radius_mm": row["radius_mm"],
                            }
                        ],
                    },
                )
                self.assertEqual(result["state"], "pass", result)

    def test_invalid_interface(self):
        for ports in (
            [port(), port()],
            [port(id="P.1")],
            [port(local_direction=[0, 0, 1])],
            [port(local_direction=[1, 1, 0])],
            [port(local_mm=[195, 0, 62.5])],
        ):
            with self.subTest(ports=ports), self.assertRaises(ValueError):
                handoff(ports)
