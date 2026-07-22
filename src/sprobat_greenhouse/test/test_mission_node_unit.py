import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

from math import pi

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

from sprobat_greenhouse.mission_node import MissionNode, normalize_angle, normalize_angle_positive
from sprobat_greenhouse.waypoint_loader import Waypoint


class TestMissionNodeStateMachine(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls._owns_context = not rclpy.ok()
        if cls._owns_context:
            rclpy.init()

    @classmethod
    def tearDownClass(cls):
        if cls._owns_context and rclpy.ok():
            rclpy.shutdown()

    def setUp(self):
        self.node = MissionNode()
        self.node._wait_for_nav2 = MagicMock(return_value=True)
        self.node.row_is_clear = MagicMock(return_value=True)
        self.node.back_out_of_row = MagicMock()
        self.published = []
        self.node._status_pub.publish = MagicMock(
            side_effect=lambda msg: self.published.append(msg.data))
        # Record every waypoint actually driven, as rounded (x, y) tuples.
        self.driven = []

    def tearDown(self):
        self.node.destroy_node()

    def _field_file(self, rows_y=(0.5, 1.5, 2.5), start_side='west'):
        field = {'field': {
            'rows_y': list(rows_y),
            'row_west_x': -0.5,
            'row_east_x': 6.5,
            'turnaround_west_x': -0.7,
            'turnaround_east_x': 6.7,
            'start_side': start_side,
        }}
        f = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False)
        yaml.safe_dump(field, f)
        f.close()
        self.node._waypoints_file = f.name

    def _record_driver(self, fail=lambda wp: False):
        """Install a send_goal_and_wait that records driven waypoints and fails
        those for which fail(wp) is True."""
        def _send(wp):
            self.driven.append((round(wp.x, 2), round(wp.y, 2)))
            return (False, 'ABORTED') if fail(wp) else (True, 'SUCCEEDED')
        self.node.send_goal_and_wait = MagicMock(side_effect=_send)

    def _first_row3_endpoint(self):
        """First coverage endpoint (a row-3 y=2.5 point) actually driven --
        tells us which side row 3 was entered from."""
        return next(((x, y) for (x, y) in self.driven if y == 2.5), None)

    def _path_with_poses(self, xy_list):
        """Real nav_msgs/Path with real PoseStamped poses at the given (x, y)
        points, for exercising row_is_clear's actual path_length /
        _path_stays_in_corridor logic instead of mocking it away."""
        path = Path()
        for x, y in xy_list:
            pose = PoseStamped()
            pose.pose.position.x = x
            pose.pose.position.y = y
            path.poses.append(pose)
        return path

    # -- happy path ----------------------------------------------------------

    def test_all_rows_succeed(self):
        self._field_file()
        self._record_driver()

        self.node.run_mission()

        self.assertEqual(self.node.rows_completed, 3)
        self.assertEqual(self.node.rows_failed, 0)
        self.assertEqual(sum('ROW_COMPLETE' in m for m in self.published), 3)
        self.assertEqual(self._first_row3_endpoint(), (-0.7, 2.5))

    # -- proactive skip ------------------------------------------------------

    def test_proactive_block_skips_without_entering_and_keeps_side(self):
        self._field_file()
        self._record_driver()
        # Row 2 (centreline y=1.5) is reported blocked by the proactive check.
        self.node.row_is_clear = MagicMock(
            side_effect=lambda entry_x, exit_wp: exit_wp.y != 1.5)

        self.node.run_mission()

        self.assertEqual(self.node.rows_completed, 2)
        self.assertEqual(self.node.rows_failed, 1)
        self.assertTrue(any('ROW_BLOCKED_SKIPPING' in m for m in self.published))
        self.node.back_out_of_row.assert_not_called()
        self.assertNotIn((-0.5, 1.5), self.driven)
        self.assertEqual(self._first_row3_endpoint(), (6.7, 2.5))

    # -- reactive skip -------------------------------------------------------

    def test_reactive_block_reverses_out_and_keeps_side(self):
        self._field_file()
        self._record_driver(fail=lambda wp: round(wp.x, 2) == -0.5 and round(wp.y, 2) == 1.5)

        self.node.run_mission()

        self.assertEqual(self.node.rows_completed, 2)
        self.assertEqual(self.node.rows_failed, 1)
        self.assertTrue(any('ROW_FAILED_SKIPPING' in m and 'reactive' in m
                             for m in self.published))
        self.node.back_out_of_row.assert_called_once()
        self.assertEqual(self._first_row3_endpoint(), (6.7, 2.5))

    def test_retry_count_on_reactive_block(self):
        self._field_file(rows_y=(0.5, 1.5))
        self.node._row_retries = 1
        calls = {'exit2': 0}

        def _send(wp):
            self.driven.append((round(wp.x, 2), round(wp.y, 2)))
            if round(wp.x, 2) == -0.5 and round(wp.y, 2) == 1.5:
                calls['exit2'] += 1
                return (False, 'ABORTED')
            return (True, 'SUCCEEDED')
        self.node.send_goal_and_wait = MagicMock(side_effect=_send)

        self.node.run_mission()
        self.assertEqual(calls['exit2'], 2)
        self.assertEqual(self.node.rows_completed, 1)
        self.assertEqual(self.node.rows_failed, 1)

    # -- back_out_of_row real body --------------------------------------------

    def test_back_out_of_row_drives_reversed_heading_and_reports_escape(self):
        del self.node.back_out_of_row  # setUp mocks it; restore the real method
        self.node._clear_costmaps = MagicMock()
        driven = []
        self.node.drive_to_waypoint = MagicMock(
            side_effect=lambda wp, *_: (driven.append(wp), (True, 'SUCCEEDED', 1))[1])
        retreat_wp = Waypoint(1.0, 0.5, 0.0)  # row mouth, facing east (entry_yaw=0)

        self.node.back_out_of_row(2, 3, 3, retreat_wp)

        self.assertEqual(len(driven), 1)
        facing_out = driven[0]
        self.assertEqual((facing_out.x, facing_out.y), (1.0, 0.5))
        self.assertAlmostEqual(facing_out.yaw, pi)  # reversed, wrapped into [0, 2*pi)
        self.assertTrue(any('ROW_ESCAPED' in m for m in self.published))

    def test_back_out_of_row_reports_failure_when_drive_fails(self):
        del self.node.back_out_of_row  # setUp mocks it; restore the real method
        self.node._clear_costmaps = MagicMock()
        self.node.drive_to_waypoint = MagicMock(return_value=(False, 'ABORTED', 2))
        retreat_wp = Waypoint(1.0, 0.5, pi)  # row mouth, facing west (entry_yaw=pi)

        self.node.back_out_of_row(2, 3, 3, retreat_wp)

        self.assertTrue(any('ROW_ESCAPE_FAILED' in m and 'ABORTED' in m and '2 attempt' in m
                             for m in self.published))

    # -- row_is_clear real logic ----------------------------------------------

    def test_row_is_clear_true_for_short_in_corridor_path(self):
        del self.node.row_is_clear  # setUp mocks it; restore the real method
        self.node._planner_client.wait_for_server = MagicMock(return_value=True)
        path = self._path_with_poses([(0.0, 0.5), (3.0, 0.5), (6.0, 0.5)])
        self.node._call_action = MagicMock(
            return_value=(GoalStatus.STATUS_SUCCEEDED, SimpleNamespace(path=path), None))

        self.assertTrue(self.node.row_is_clear(0.0, Waypoint(6.0, 0.5, 0.0)))

    def test_row_is_clear_false_when_path_leaves_corridor_y_band(self):
        del self.node.row_is_clear  # setUp mocks it; restore the real method
        self.node._planner_client.wait_for_server = MagicMock(return_value=True)
        path = self._path_with_poses([(0.0, 0.5), (3.0, 2.5), (6.0, 0.5)])
        self.node._call_action = MagicMock(
            return_value=(GoalStatus.STATUS_SUCCEEDED, SimpleNamespace(path=path), None))

        self.assertFalse(self.node.row_is_clear(0.0, Waypoint(6.0, 0.5, 0.0)))

    def test_row_is_clear_false_when_path_too_long(self):
        del self.node.row_is_clear  # setUp mocks it; restore the real method
        self.node._planner_client.wait_for_server = MagicMock(return_value=True)
        # straight=6.0, blocked_path_ratio default 1.5 -> 9.0 m threshold;
        # stays in the y=0.5 corridor the whole way but detours far in x.
        path = self._path_with_poses([(0.0, 0.5), (20.0, 0.5), (6.0, 0.5)])
        self.node._call_action = MagicMock(
            return_value=(GoalStatus.STATUS_SUCCEEDED, SimpleNamespace(path=path), None))

        self.assertFalse(self.node.row_is_clear(0.0, Waypoint(6.0, 0.5, 0.0)))

    # -- degenerate / safety -------------------------------------------------

    def test_mission_aborts_cleanly_if_action_server_never_appears(self):
        self.node._wait_for_nav2 = MagicMock(return_value=False)
        self._field_file(rows_y=(0.5,))

        self.node.run_mission()  # must not raise

        self.assertTrue(any('MISSION_ABORTED' in m for m in self.published))

    def test_send_goal_and_wait_swallows_exceptions_from_action_client(self):
        self.node._nav_client.send_goal_async = MagicMock(side_effect=RuntimeError('boom'))

        ok, status = self.node.send_goal_and_wait(Waypoint(0.0, 0.0, 0.0))

        self.assertFalse(ok)
        self.assertEqual(status, 'EXCEPTION')


class TestNormalizeAngle(unittest.TestCase):
    """normalize_angle backs _reorient_to's "how far do I need to rotate"
    computation -- signed output so the sign gives turn direction."""

    def test_already_in_range_unchanged(self):
        self.assertAlmostEqual(normalize_angle(0.5), 0.5)
        self.assertAlmostEqual(normalize_angle(-0.5), -0.5)

    def test_wraps_positive_overflow(self):
        # pi + 0.1 should wrap to -(pi - 0.1)
        self.assertAlmostEqual(normalize_angle(pi + 0.1), -(pi - 0.1))

    def test_wraps_negative_overflow(self):
        self.assertAlmostEqual(normalize_angle(-pi - 0.1), pi - 0.1)

    def test_large_multiple_wraps(self):
        self.assertAlmostEqual(normalize_angle(3 * pi + 0.2), -pi + 0.2)

    def test_typical_reorientation_delta(self):
        current_yaw = 2.51
        target_yaw = pi
        delta = normalize_angle(target_yaw - current_yaw)
        self.assertAlmostEqual(delta, pi - 2.51, places=3)


class TestNormalizeAnglePositive(unittest.TestCase):
    """normalize_angle_positive backs back_out_of_row's reversed-heading
    computation -- unsigned [0, 2*pi) output, since that's what a Waypoint's
    stored yaw needs to be."""

    def test_already_in_range_unchanged(self):
        self.assertAlmostEqual(normalize_angle_positive(0.0), 0.0)
        self.assertAlmostEqual(normalize_angle_positive(1.0), 1.0)

    def test_wraps_positive_overflow(self):
        self.assertAlmostEqual(normalize_angle_positive(2 * pi + 0.3), 0.3)

    def test_wraps_negative_input(self):
        self.assertAlmostEqual(normalize_angle_positive(-0.3), 2 * pi - 0.3)

    def test_large_multiple_wraps(self):
        self.assertAlmostEqual(normalize_angle_positive(5 * pi + 0.2), pi + 0.2)


if __name__ == '__main__':
    unittest.main()
