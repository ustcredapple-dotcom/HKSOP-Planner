import json
import unittest

from hksop_planner.adapters import Option
from hksop_planner.geometry import Board, Box
from hksop_planner.supports import Post, allocate, describe

X, Z = (1, 0, 0), (0, 0, 1)
PLATE = Board("plate", (0, 0, 0), Z, X, (175, 175, 10), ("front", "back"))
FRONT, BACK = PLATE.faces()
POST = Post("plate", "front", (1, 1), 38, 50)
FAR_BODY = Box((40, 40, 70), (60, 60, 90))


class SupportsTests(unittest.TestCase):
    def test_read_replay_fields_and_reject_invalid_values(self):
        self.assertEqual(Post.read(json.loads(json.dumps(POST.data()))), POST)
        for invalid in (
            {"board_id": " "},
            {"side": "top"},
            {"ij": [True, 1]},
            {"ij": [1.0, 1]},
            {"ij": [-1, 1]},
            {"diameter_mm": 37.99},
            {"diameter_mm": True},
            {"diameter_mm": float("inf")},
            {"length_mm": float("nan")},
            {"length_mm": 0},
            {"extra": 1},
        ):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                Post.read(POST.data() | invalid)
        with self.assertRaises(ValueError):
            Post.read({"board_id": "plate"})

    def test_description_uses_board_frame_and_catalog_sizes(self):
        board = Board("plate", (10, 20, 30), X, Z, (175, 175, 10), ("back",))
        post = Post.read(POST.data() | {"side": "back"})
        actual = describe(post, board)
        self.assertEqual(actual["center_mm"], [5, -30, -20])
        self.assertEqual(actual["end_mm"], [-45, -30, -20])
        self.assertEqual(actual["envelope_mm"], [[-45, -49, -39], [5, -11, -1]])
        self.assertEqual(actual["catalog_model"], "LBTEK OP1.5-50B6")
        actual = describe(Post.read(post.data() | {"length_mm": 51}), board)
        self.assertNotIn("catalog_model", actual)
        actual = describe(Post.read(post.data() | {"diameter_mm": 40}), board)
        self.assertNotIn("catalog_model", actual)

    def test_description_rejects_invalid_board_side_and_hole(self):
        for change in ({"board_id": "other"}, {"ij": [0, 1]}, {"ij": [1, 7]}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                describe(Post.read(POST.data() | change), PLATE)
        board = Board("plate", (0, 0, 0), Z, X, (175, 175, 10), ("back",))
        with self.assertRaises(ValueError):
            describe(POST, board)

    def test_fixed_posts_are_opt_in_and_reserve_physical_columns(self):
        reasons = []
        self.assertEqual(allocate([PLATE], [], [], [], False, 38, 50, reasons.append), [])
        result = allocate([PLATE], [], [], [POST], False, 38, 50, reasons.append)
        self.assertEqual(result, [describe(POST, PLATE)])
        self.assertEqual(reasons, [])

        other_side = Post("plate", "back", (1, 5), 38, 50)
        self.assertIsNone(
            allocate([PLATE], [], [], [POST, other_side], False, 38, 50, reasons.append)
        )
        self.assertEqual(reasons.pop(), "support_hole_occupied")

        option = Option(BACK, FAR_BODY, (), {"hole_ij": [1, 5]}, None)
        self.assertIsNone(allocate([PLATE], [option], [], [POST], False, 38, 50, reasons.append))
        self.assertEqual(reasons.pop(), "support_hole_occupied")

    def test_fixed_post_respects_all_collision_envelopes(self):
        other = Board("other", (-50, -50, 42), Z, X, (25, 25, 2), ("front",))
        obstacle = Box((-60, -60, 40), (-45, -45, 60))
        beam = ((-70, -80, 30), (-70, 0, 30), 1)
        adjacent = Post("plate", "front", (2, 1), 38, 50)
        cases = (
            ([PLATE, other], [], [], [POST], "support_intersects_board"),
            ([PLATE], [], [("keepout", obstacle)], [POST], "support_intersects_obstacle"),
            (
                [PLATE],
                [Option(FRONT, obstacle, (), {}, None)],
                [],
                [POST],
                "support_intersects_adapter",
            ),
            (
                [PLATE],
                [Option(FRONT, FAR_BODY, (beam,), {}, None)],
                [],
                [POST],
                "support_blocks_beam",
            ),
            ([PLATE], [], [], [POST, adjacent], "support_intersects_post"),
        )
        for boards, options, obstacles, fixed, reason in cases:
            reasons = []
            with self.subTest(reason=reason):
                self.assertIsNone(
                    allocate(boards, options, obstacles, fixed, False, 38, 50, reasons.append)
                )
                self.assertEqual(reasons, [reason])

    def test_auto_posts_are_separated_and_use_an_available_face(self):
        reasons = []
        option = Option(FRONT, FAR_BODY, (), {"hole_ij": [3, 3]}, None)
        result = allocate([PLATE], [option], [], [], True, 38, 50, reasons.append)
        self.assertEqual({p["side"] for p in result}, {"back"})
        expected = {(1, 1), (1, 5), (5, 1), (5, 5)}
        self.assertEqual({tuple(p["ij"]) for p in result}, expected)

        obstruction = Box((-87.5, -87.5, -56), (87.5, 87.5, -6))
        result = allocate(
            [PLATE], [option], [("back wall", obstruction)], [], True, 38, 50, reasons.append
        )
        self.assertEqual({p["side"] for p in result}, {"front"})
        self.assertEqual({tuple(p["ij"]) for p in result}, expected)
        self.assertEqual(reasons, [])

    def test_auto_posts_try_nearby_holes_and_can_fail(self):
        reasons = []
        obstruction = Box((-69, 68, -40), (-67, 69, -30))
        result = allocate(
            [PLATE], [], [("corner obstruction", obstruction)], [], True, 38, 50, reasons.append
        )
        self.assertEqual(len(result), 4)
        self.assertEqual({p["side"] for p in result}, {"back"})
        self.assertNotIn([1, 1], [p["ij"] for p in result])
        self.assertEqual(reasons, [])

        narrow = Board("small", (0, 0, 0), Z, X, (100, 100, 10), ("front",))
        self.assertIsNone(allocate([narrow], [], [], [], True, 38, 50, reasons.append))
        self.assertEqual(reasons, ["support_no_placement:small"])
