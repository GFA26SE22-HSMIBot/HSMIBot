"""Phase 3: safe point ranking, KEEP_OUT filter, fallback ordering."""

import unittest

from robot_agent.emergency.keep_out import path_crosses_keep_out, point_in_keep_out
from robot_agent.emergency.safe_point_selector import select_safe_endpoint
from robot_agent.world_model.models import EndpointModel, MapModel, WorldPoint, ZoneModel
from robot_agent.world_model.store import WorldModelStore


def _store(zones, endpoints):
    return WorldModelStore(
        MapModel(1, "lab", "1"),
        zones,
        endpoints,
        [],
    )


class SafePointSelectorTest(unittest.TestCase):
    def test_ranks_by_path_length_then_endpoint_id(self):
        endpoints = (
            EndpointModel(20, 1, "far", "SAFE", 10.0, 0.0, 0.0, 0.0),
            EndpointModel(10, 1, "near", "SAFE", 1.0, 0.0, 0.0, 0.0),
            EndpointModel(15, 1, "mid", "SAFE", 5.0, 0.0, 0.0, 0.0),
        )
        store = _store((), endpoints)

        def plan(_x, _y, _yaw, endpoint):
            length = abs(endpoint.position_x)
            return [(0.0, 0.0), (length, 0.0)]

        result = select_safe_endpoint(store, 0.0, 0.0, 0.0, plan)
        self.assertEqual(result.status, "SAFE_SELECTED")
        self.assertEqual(result.selected.endpoint_id, 10)
        self.assertEqual(result.fallback_endpoint_ids, ("15", "20"))

    def test_rejects_goal_inside_keep_out(self):
        zone = ZoneModel(
            1,
            1,
            "ko",
            "KEEP_OUT",
            (
                WorldPoint(0.0, 0.0),
                WorldPoint(4.0, 0.0),
                WorldPoint(4.0, 4.0),
                WorldPoint(0.0, 4.0),
            ),
        )
        endpoints = (EndpointModel(1, 1, "inside", "SAFE", 2.0, 2.0, 0.0, 0.0),)
        store = _store((zone,), endpoints)

        def plan(_x, _y, _yaw, endpoint):
            return [(0.0, 0.0), (endpoint.position_x, endpoint.position_y)]

        result = select_safe_endpoint(store, 0.0, 0.0, 0.0, plan)
        self.assertEqual(result.status, "RETREAT_BLOCKED")
        self.assertIsNone(result.selected)
        self.assertEqual(result.candidates[0].reject_reason, "GOAL_IN_KEEP_OUT_ZONE")

    def test_rejects_path_crossing_keep_out(self):
        zone = ZoneModel(
            1,
            1,
            "ko",
            "KEEP_OUT",
            (
                WorldPoint(2.0, -1.0),
                WorldPoint(3.0, -1.0),
                WorldPoint(3.0, 5.0),
                WorldPoint(2.0, 5.0),
            ),
        )
        endpoints = (EndpointModel(5, 1, "beyond", "SAFE", 6.0, 2.0, 0.0, 0.0),)
        store = _store((zone,), endpoints)

        def plan(_x, _y, _yaw, _endpoint):
            return [(0.0, 0.0), (1.0, 0.0), (2.5, 2.0), (6.0, 2.0)]

        self.assertTrue(path_crosses_keep_out([(0.0, 0.0), (6.0, 2.0)], store.zones))
        result = select_safe_endpoint(store, 0.0, 0.0, 0.0, plan)
        self.assertEqual(result.status, "RETREAT_BLOCKED")
        self.assertEqual(result.candidates[0].reject_reason, "PATH_CROSSES_KEEP_OUT")

    def test_point_in_keep_out_boundary_counts_inside(self):
        zone = ZoneModel(
            1,
            1,
            "ko",
            "KEEP_OUT",
            (
                WorldPoint(0.0, 0.0),
                WorldPoint(2.0, 0.0),
                WorldPoint(2.0, 2.0),
                WorldPoint(0.0, 2.0),
            ),
        )
        self.assertTrue(point_in_keep_out(0.0, 1.0, (zone,)))
        self.assertFalse(point_in_keep_out(3.0, 3.0, (zone,)))


if __name__ == "__main__":
    unittest.main()