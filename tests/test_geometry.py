import math
import unittest
from itertools import permutations, product

from hksop_planner.geometry import (
    Board,
    Box,
    cross,
    obstacle_boxes,
    scale,
    unit,
    vec,
    world_box,
)

X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
PLATE = {
    "id": "plate",
    "center_mm": [10, 20, 30],
    "u": X,
    "normal": Z,
    "size_mm": [100, 60, 10],
    "sides": ["front", "back"],
}
COIL = {
    "id": "bias",
    "kind": "coil",
    "center_mm": [0, 0, 0],
    "axis": Z,
    "inner_radius_mm": 10,
    "outer_radius_mm": 25,
    "thickness_mm": 8,
}


class GeometryTests(unittest.TestCase):
    def test_frame_at_center_of_each_surface(self):
        plate = Board.from_dict(PLATE)
        top, back = plate.faces()
        self.assertEqual(top.center, (10, 20, 35))
        self.assertEqual(back.center, (10, 20, 25))
        self.assertEqual(back.world((4, 8, 2)), (14, 12, 23))
        self.assertEqual(back.vector((4, 8, 2)), (4, -8, -2))
        self.assertEqual(plate.box, Box((-40, -10, 25), (60, 50, 35)))
        self.assertEqual(world_box(back, (4, 8, 2), (6, 4, 2)), Box((11, 10, 22), (17, 14, 24)))

    def test_all_signed_cartesian_frames(self):
        for (x, z), (a, b) in product(permutations([X, Y, Z], 2), product([-1, 1], repeat=2)):
            plate = Board.from_dict(dict(PLATE, u=scale(x, a), normal=scale(z, b)))
            for face in plate.faces():
                self.assertEqual(cross(face.u, face.v), face.n)
                self.assertEqual(face.local(face.world((1, 2, 3))), (1, 2, 3))
                self.assertEqual(face.local(plate.center), (0, 0, -5))
                self.assertEqual(world_box(face, (0, 0, -5), plate.size), plate.box)

    def test_single_side_never_exposes_other_face(self):
        plate = Board.from_dict(dict(PLATE, sides=["back"], normal=Y, u=Z))
        self.assertEqual([face.side for face in plate.faces()], ["back"])
        self.assertEqual(plate.box, Box((-20, 15, -20), (40, 25, 80)))

    def test_reject_invalid_frames(self):
        for change in (
            {"u": (1, 1, 0)},
            {"u": (2, 0, 0)},
            {"normal": X},
            {"normal": (0, 0, 0)},
            {"size_mm": [10, 0, 1]},
            {"sides": []},
            {"sides": ["front", "front"]},
            {"sides": "back"},
            {"sides": ["left"]},
            {"extra": True},
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                Board.from_dict(PLATE | change)

    def test_numeric_checks(self):
        for v in ("abc", None, [1, 2], [True, 0, 0], [math.inf, 0, 0], [0, 0, math.nan]):
            with self.subTest(v=v), self.assertRaises(ValueError):
                vec(v)
        with self.assertRaises(ValueError):
            unit((0, 0, 0))
        self.assertEqual(unit((0, 3, 4)), (0, 0.6, 0.8))

    def test_finite_swept_beam(self):
        d = {"id": "post", "kind": "box", "min_mm": [1, 1, 1], "max_mm": [2, 2, 2]}
        [box] = obstacle_boxes(d)
        self.assertFalse(box.blocks((0, 0, 0), (0.5, 0.5, 0.5), 0.49))
        self.assertTrue(box.blocks((3, 3, 3), (0, 0, 0)))
        self.assertFalse(box.blocks((1, 0, 0), (0, 1, 1)))
        self.assertTrue(box.blocks((0, 0, 1), (4, 0, 1), 1))
        self.assertFalse(box.blocks((0, 0, 1), (4, 0, 1), 0.99))
        self.assertTrue(box.blocks((2, 2, 2), (2, 2, 2)))
        self.assertTrue(box.intersects(Box((2, 2, 2), (3, 3, 3))))
        self.assertFalse(box.intersects(Box((2, 2, 2.1), (3, 3, 3))))
        with self.assertRaises(ValueError):
            box.blocks(X, Y, -1)

    def test_coil_keeps_bore_open_and_covers_winding(self):
        for axis in (X, Y, Z, (0, 0, -1)):
            boxes = obstacle_boxes(dict(COIL, axis=axis))
            start, end = scale(axis, -20), scale(axis, 20)
            self.assertFalse(any(box.blocks(start, end, 5) for box in boxes))
            self.assertTrue(any(box.blocks(start, end, 11) for box in boxes))
        boxes = obstacle_boxes(COIL)
        for degree in range(0, 360, 3):
            a = math.radians(degree)
            for r in (10, 14, 25):
                p = (r * math.cos(a), r * math.sin(a), 4)
                self.assertTrue(any(box.blocks(p, p, 0) for box in boxes), p)
        self.assertFalse(any(box.blocks((0, 0, 6), (30, 0, 6), 1) for box in boxes))

    def test_invalid_obstacles(self):
        for change in (
            {"kind": "unknown"},
            {"inner_radius_mm": -1},
            {"inner_radius_mm": 25},
            {"axis": (0, 0, 0.5)},
            {"thickness_mm": 0},
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                obstacle_boxes(COIL | change)
        with self.assertRaises(ValueError):
            Box((2, 2, 2), (1, 2, 2))
