# Direction-aware boustrophedon row-following mission node. Drives rows one
# NavigateToPose goal at a time, skips proactively-blocked rows before
# entering, and reactively backs a stuck robot out of a row mid-corridor.
# Progress is published on /mission/status.
from math import atan2, cos, degrees, hypot, pi, sin
import time

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from sprobat_greenhouse.waypoint_loader import (
    WEST,
    Waypoint,
    load_field,
    other_side,
)

# Maps GoalStatus ints to readable names for logging.
_STATUS_NAME = {
    GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
    GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
    GoalStatus.STATUS_EXECUTING: 'EXECUTING',
    GoalStatus.STATUS_CANCELING: 'CANCELING',
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}


# Build a stamped PoseStamped from a Waypoint's x, y, yaw.
def pose_from_waypoint(wp: Waypoint, frame_id: str, stamp) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.header.stamp = stamp
    pose.pose.position.x = wp.x
    pose.pose.position.y = wp.y
    pose.pose.position.z = 0.0
    pose.pose.orientation.z = sin(wp.yaw / 2.0)
    pose.pose.orientation.w = cos(wp.yaw / 2.0)
    return pose


# Sum consecutive pose-to-pose distances to get a path's total length.
def path_length(path) -> float:
    total = 0.0
    poses = path.poses
    for a, b in zip(poses, poses[1:]):
        total += hypot(b.pose.position.x - a.pose.position.x,
                       b.pose.position.y - a.pose.position.y)
    return total


# Wrap an angle in radians to [-pi, pi). Use for turn deltas / heading
# deviations, where the sign indicates direction (left vs. right).
def normalize_angle(angle: float) -> float:
    return (angle + pi) % (2 * pi) - pi


# Wrap an angle in radians to [0, 2*pi). Use only for absolute headings
# stored on a waypoint, never for a turn delta -- Nav2's Spin action and the
# heading-deviation checks in this file rely on normalize_angle's signed
# [-pi, pi) output to get direction and shortest-distance behavior right.
def normalize_angle_positive(angle: float) -> float:
    return angle % (2 * pi)


# Plans and drives the boustrophedon mission over all rows in the field.
class MissionNode(Node):

    # Declares parameters, creates action/service clients and the TF listener.
    def __init__(self):
        super().__init__('mission_node')

        default_waypoints = f"{get_package_share_directory('sprobat_greenhouse')}/config/waypoints.yaml"
        self.declare_parameter('waypoints_file', default_waypoints)
        self.declare_parameter('row_retries', 1)
        # Default one-shot behaviour (main exits after the mission). Set True to
        # keep spinning afterwards so a supervising launch system owns our
        # lifetime instead of us self-terminating -- the launch test relies on
        # this so the process doesn't exit out from under it mid-test.
        self.declare_parameter('spin_after_mission', False)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('action_server_timeout_sec', 30.0)
        self.declare_parameter('blocked_path_ratio', 1.5)
        self.declare_parameter('robot_base_frame', 'base_footprint')
        self.declare_parameter('reorient_tolerance_rad', 0.05)
        # Safety-net only -- see send_goal_and_wait for the primary defense
        # (heading-deviation cancel); this just bounds a wedged goal that
        # never returns at all.
        self.declare_parameter('nav_result_timeout_sec', 90.0)
        self.declare_parameter('spin_result_timeout_sec', 20.0)
        self.declare_parameter('planner_result_timeout_sec', 10.0)
        self.declare_parameter('retry_backoff_sec', 2.0)
        self.declare_parameter('row_lateral_tolerance_m', 0.4)
        self.declare_parameter('post_turn_settle_sec', 0.3)
        self.declare_parameter('tf_lookup_retries', 3)
        self.declare_parameter('tf_retry_delay_sec', 0.1)
        # Max heading swing before send_goal_and_wait cancels the goal (see there).
        self.declare_parameter('max_heading_deviation_rad', 2.8)

        self._waypoints_file = self.get_parameter('waypoints_file').value
        self._row_retries = int(self.get_parameter('row_retries').value)
        self._spin_after_mission = bool(self.get_parameter('spin_after_mission').value)
        self._frame_id = self.get_parameter('frame_id').value
        self._server_timeout = float(self.get_parameter('action_server_timeout_sec').value)
        self._blocked_path_ratio = float(self.get_parameter('blocked_path_ratio').value)
        self._robot_base_frame = self.get_parameter('robot_base_frame').value
        self._reorient_tolerance = float(self.get_parameter('reorient_tolerance_rad').value)
        self._nav_result_timeout = float(self.get_parameter('nav_result_timeout_sec').value)
        self._spin_result_timeout = float(self.get_parameter('spin_result_timeout_sec').value)
        self._planner_result_timeout = float(self.get_parameter('planner_result_timeout_sec').value)
        self._retry_backoff_sec = float(self.get_parameter('retry_backoff_sec').value)
        self._row_lateral_tolerance = float(self.get_parameter('row_lateral_tolerance_m').value)
        self._post_turn_settle_sec = float(self.get_parameter('post_turn_settle_sec').value)
        self._tf_lookup_retries = int(self.get_parameter('tf_lookup_retries').value)
        self._tf_retry_delay_sec = float(self.get_parameter('tf_retry_delay_sec').value)
        self._max_heading_deviation = float(self.get_parameter('max_heading_deviation_rad').value)

        self._status_pub = self.create_publisher(String, '/mission/status', 10)
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._spin_client = ActionClient(self, Spin, 'spin')
        self._planner_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self._clear_local_costmap = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self._clear_global_costmap = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.rows_completed = 0
        self.rows_failed = 0

    # -- progress reporting -------------------------------------------------

    # Publishes and logs one mission-progress line.
    def publish_status(self, row_id, waypoint_index, waypoint_count, state, wp=None, note=''):
        msg = f'row={row_id} waypoint={waypoint_index}/{waypoint_count} state={state}'
        if wp:
            msg += f' coords=({wp.x:.2f},{wp.y:.2f},{wp.yaw:.2f})'
        if note:
            msg += f' note="{note}"'
        self._status_pub.publish(String(data=msg))
        self.get_logger().info(msg)

    # -- Nav2 interaction -----------------------------------------------------

    # Blocks on a future in small slices up to timeout_sec, so calls can't hang forever.
    def _wait_for_future(self, future, timeout_sec):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)
        return future.done()

    # Sends one action goal and waits for its result, with a timeout and cancel-on-timeout.
    # feedback_callback is passed straight to the action client if given.
    # goal_handle_box, if given, gets the accepted goal handle appended to it
    # -- lets a caller's feedback_callback cancel this same goal later
    # (send_goal_async's own future isn't available to it directly).
    def _call_action(self, client, goal, result_timeout_sec, feedback_callback=None, goal_handle_box=None):
        try:
            send_future = client.send_goal_async(goal, feedback_callback=feedback_callback)
            if not self._wait_for_future(send_future, self._server_timeout):
                self.get_logger().warn('goal send timed out waiting for server acceptance')
                return None, None, 'SEND_TIMEOUT'
            goal_handle = send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                return None, None, 'REJECTED'
            if goal_handle_box is not None:
                goal_handle_box.append(goal_handle)

            result_future = goal_handle.get_result_async()
            if not self._wait_for_future(result_future, result_timeout_sec):
                self.get_logger().warn(
                    f'goal result timed out after {result_timeout_sec:.0f}s; canceling to avoid a dangling goal')
                cancel_future = goal_handle.cancel_goal_async()
                self._wait_for_future(cancel_future, self._server_timeout)
                return None, None, 'RESULT_TIMEOUT'
            wrapper = result_future.result()
            return wrapper.status, wrapper.result, None
        except Exception as exc:
            self.get_logger().warn(f'action call raised {exc!r}')
            return None, None, 'EXCEPTION'

    # Best-effort clear of both costmaps before a retry.
    def _clear_costmaps(self):
        for client, name in ((self._clear_local_costmap, 'local'), (self._clear_global_costmap, 'global')):
            if not client.wait_for_service(timeout_sec=1.0):
                self.get_logger().warn(f'{name} costmap clear service unavailable; skipping')
                continue
            self._wait_for_future(client.call_async(ClearEntireCostmap.Request()), 2.0)

    # A path that stays within row_lateral_tolerance of target_y its whole
    # length is basically a direct route; one that wanders further off is
    # detouring out of the row (e.g. via a neighbouring corridor). Used by
    # the proactive check, row_is_clear, below.
    def _path_stays_in_corridor(self, path, target_y) -> bool:
        return all(abs(p.pose.position.y - target_y) <= self._row_lateral_tolerance
                   for p in path.poses)

    # Sends one NavigateToPose goal and waits for it to finish. Also cancels
    # proactively if the robot's heading swings past max_heading_deviation_rad
    # from wp.yaw -- Nav2's stock BT recovery (Spin/BackUp) isn't
    # obstacle-aware and can spin the robot back into a ~1 m corridor's own
    # blockage (confirmed in testing), so we preempt it rather than wait for
    # it to give up on its own. feedback_callback is non-blocking, so calling
    # cancel_goal_async() straight from it is safe.
    def send_goal_and_wait(self, wp: Waypoint):
        pose = pose_from_waypoint(wp, self._frame_id, self.get_clock().now().to_msg())
        goal_handle_box = []
        canceled = {'flag': False}

        def feedback_callback(feedback_msg):
            if canceled['flag'] or not goal_handle_box:
                return
            orientation = feedback_msg.feedback.current_pose.pose.orientation
            current_yaw = 2.0 * atan2(orientation.z, orientation.w)
            if abs(normalize_angle(current_yaw - wp.yaw)) > self._max_heading_deviation:
                canceled['flag'] = True
                self.get_logger().warn(
                    'canceling: robot has turned more than '
                    f'{degrees(self._max_heading_deviation):.0f} deg away from the goal '
                    'heading, treating as Nav2 recovery turning it off-target rather than '
                    'a transient issue')
                goal_handle_box[0].cancel_goal_async()

        status, _, reason = self._call_action(
            self._nav_client, NavigateToPose.Goal(pose=pose), self._nav_result_timeout,
            feedback_callback=feedback_callback, goal_handle_box=goal_handle_box)
        if status is None:
            return False, reason
        return status == GoalStatus.STATUS_SUCCEEDED, _STATUS_NAME.get(status, str(status))

    # Drives one waypoint, retrying with a costmap clear + backoff between attempts.
    def navigate_with_retries(self, wp: Waypoint, row_id, idx, count, retries=None):
        succeeded, status_name = False, ''
        attempt = 0
        if retries is None:
            retries = self._row_retries
        while attempt <= retries and not succeeded:
            if attempt > 0:
                self.publish_status(row_id, idx, count, 'RETRYING', wp, note=f'attempt {attempt + 1}')
                time.sleep(self._retry_backoff_sec)
            else:
                self.publish_status(row_id, idx, count, 'NAVIGATING', wp)
            self._clear_costmaps()
            succeeded, status_name = self.send_goal_and_wait(wp)
            attempt += 1
            # CANCELED only ever happens here via send_goal_and_wait's own
            # heading-deviation check confirming Nav2 recovery has turned
            # the robot off-target (nothing else in this file cancels the
            # main nav goal and waits for that result) -- retrying the
            # identical waypoint won't change anything about a real,
            # unmoved obstruction, so stop burning retries on it and let
            # the caller move straight to the reactive escape.
            if status_name == 'CANCELED':
                break
        return succeeded, status_name, attempt

    # Waits for the navigate_to_pose action server to come up.
    def _wait_for_nav2(self) -> bool:
        self.get_logger().info('Waiting for navigate_to_pose action server...')
        return self._nav_client.wait_for_server(timeout_sec=self._server_timeout)

    # Dry-run plans to the row's far end to check the corridor is open before entering.
    def row_is_clear(self, entry_x: float, exit_wp: Waypoint) -> bool:
        if not self._planner_client.wait_for_server(timeout_sec=self._server_timeout):
            self.publish_status(None, None, None, 'PROACTIVE_CHECK_UNAVAILABLE',
                                 note='planner action server down; skipping proactive check')
            return True
        straight = abs(exit_wp.x - entry_x)
        goal = ComputePathToPose.Goal(
            goal=pose_from_waypoint(exit_wp, self._frame_id, self.get_clock().now().to_msg()),
            planner_id='GridBased',
            use_start=False,
        )
        status, result, reason = self._call_action(self._planner_client, goal, self._planner_result_timeout)
        if status is None:
            self.publish_status(None, None, None, 'PROACTIVE_CHECK_UNAVAILABLE',
                                 note=f'planner call failed ({reason}); skipping proactive check')
            return True

        path = result.path
        if status != GoalStatus.STATUS_SUCCEEDED or len(path.poses) == 0:
            self.get_logger().warn(
                f'proactive check: planner returned {_STATUS_NAME.get(status, status)} '
                f'with {len(path.poses)} pose(s) -- treating as no path / blocked')
            return False

        length = path_length(path)
        length_ok = length <= straight * self._blocked_path_ratio
        # Path must also stay within the row's own y band, not just be short enough.
        in_corridor = self._path_stays_in_corridor(path, exit_wp.y)
        clear = length_ok and in_corridor
        if clear:
            self.get_logger().info(
                f'proactive check: plan length {length:.1f} m ~= row {straight:.1f} m, '
                f'stays in-corridor -- clear')
        else:
            self.get_logger().warn(
                f'proactive check: length_ok={length_ok} (plan {length:.1f} m vs row {straight:.1f} m '
                f'x{self._blocked_path_ratio}), in_corridor={in_corridor} -- treating as blocked')
        return clear

    # Looks up the robot's current heading via TF, retrying a few times first.
    def _current_yaw(self):
        for attempt in range(self._tf_lookup_retries):
            try:
                transform = self._tf_buffer.lookup_transform(
                    self._frame_id, self._robot_base_frame, rclpy.time.Time())
                q = transform.transform.rotation
                return 2.0 * atan2(q.z, q.w)
            except Exception as exc:
                if attempt + 1 == self._tf_lookup_retries:
                    self.get_logger().warn(
                        f'could not look up current yaw via TF after {self._tf_lookup_retries} attempt(s): {exc!r}')
                else:
                    time.sleep(self._tf_retry_delay_sec)
        return None

    # Turns in place to face target_yaw (if not already close), then verifies the result.
    def _reorient_to(self, target_yaw, row_id, waypoint_index, waypoint_count):
        current_yaw = self._current_yaw()
        if current_yaw is None:
            return
        delta = normalize_angle(target_yaw - current_yaw)
        if abs(delta) < self._reorient_tolerance:
            return
        if not self._spin_client.wait_for_server(timeout_sec=self._server_timeout):
            self.get_logger().warn('spin action server unavailable; driving at current heading')
            return
        self.publish_status(
            row_id, waypoint_index, waypoint_count, 'REORIENTING',
            note=f'rotating {degrees(delta):.0f} deg to face the next leg')
        goal = Spin.Goal(target_yaw=delta, time_allowance=Duration(sec=15))
        status, _, reason = self._call_action(self._spin_client, goal, self._spin_result_timeout)
        if status is None:
            self.get_logger().warn(f'reorientation spin failed ({reason}); driving as-is')
            return
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(f'reorientation spin {_STATUS_NAME.get(status, status)}; driving as-is')
            return

        # Confirm the spin actually landed on target_yaw; flag it if not.
        final_yaw = self._current_yaw()
        if final_yaw is not None and abs(normalize_angle(target_yaw - final_yaw)) > self._reorient_tolerance:
            self.publish_status(
                row_id, waypoint_index, waypoint_count, 'REORIENT_UNVERIFIED',
                note='spin reported success but TF heading is still off target; '
                     'downstream heading assumptions may be stale')

    # Turns to face wp's heading, then drives straight there.
    def drive_to_waypoint(self, wp: Waypoint, row_id, idx, count):
        self._reorient_to(wp.yaw, row_id, idx, count)
        self._clear_costmaps()
        return self.navigate_with_retries(wp, row_id, idx, count)

    # Turns 180 deg and drives back to the row mouth after a mid-row blockage.
    def back_out_of_row(self, row_id, waypoint_index, waypoint_count, retreat_wp: Waypoint):
        # Clear first: the local costmap marks the robot's own just-blocked
        # cell high-cost, which otherwise fails the escape goal outright with
        # "failed to generate a valid path" (confirmed in testing).
        self._clear_costmaps()
        reversed_yaw = normalize_angle_positive(retreat_wp.yaw + pi)
        facing_out = Waypoint(retreat_wp.x, retreat_wp.y, reversed_yaw)
        succeeded, status_name, attempts = self.drive_to_waypoint(
            facing_out, row_id, waypoint_index, waypoint_count)
        if succeeded:
            self.publish_status(row_id, waypoint_index, waypoint_count, 'ROW_ESCAPED', wp=facing_out,
                                note='turned around and drove back out to the row mouth; '
                                     'proceeding to next row')
        else:
            self.publish_status(
                row_id, waypoint_index, waypoint_count, 'ROW_ESCAPE_FAILED', wp=retreat_wp,
                note=f'could not drive back out (status={status_name} after {attempts} '
                     f'attempt(s)); continuing from current pose')

    # -- mission planning -----------------------------------------------------

    # Builds the approach waypoints and exit waypoint for one row, entered from entry_side.
    def plan_row(self, field, row, entry_side, prev_y, prev_yaw):
        exit_side = other_side(entry_side)
        entry_yaw = 0.0 if entry_side == WEST else pi
        approach = []
        if row.y != prev_y:
            turn_yaw = pi / 2 if row.y > prev_y else -pi / 2
            # Straight out into the headland, then turn to the new row's y level.
            approach.append(Waypoint(field.turnaround_x(entry_side), prev_y, prev_yaw))
            approach.append(Waypoint(field.turnaround_x(entry_side), row.y, turn_yaw))
        # Turn to face into the row and drive to its mouth.
        approach.append(Waypoint(field.endpoint_x(entry_side), row.y, entry_yaw))
        exit_wp = Waypoint(field.endpoint_x(exit_side), row.y, entry_yaw)
        return approach, exit_wp

    # Seconds elapsed since a given clock time.
    def _elapsed_since(self, start) -> float:
        return (self.get_clock().now() - start).nanoseconds / 1e9

    # Runs the full mission: plans, drives, and checks every row in the field.
    def run_mission(self):
        field = load_field(self._waypoints_file)
        self.publish_status(
            None, None, None, 'MISSION_STARTED',
            note=f'{len(field.rows)} row(s), start_side={field.start_side}')
        if not self._wait_for_nav2():
            self.publish_status(None, None, None, 'MISSION_ABORTED',
                                note='navigate_to_pose action server never came up')
            return

        current_side = field.start_side
        prev_y = field.rows[0].y
        prev_yaw = 0.0 if current_side == WEST else pi

        for row in field.rows:
            row_start = self.get_clock().now()
            entry_side = current_side
            approach, exit_wp = self.plan_row(field, row, entry_side, prev_y, prev_yaw)
            last_index = len(approach)
            row_ok = True

            self._clear_costmaps()

            # Drive the approach legs (headland turnaround + row entry).
            reached_entry = True
            for idx, wp in enumerate(approach):
                succeeded, status_name, _ = self.drive_to_waypoint(wp, row.id, idx, last_index)
                if not succeeded:
                    reached_entry = False
                    row_ok = False
                    self.publish_status(
                        row.id, idx, last_index, 'ROW_FAILED_SKIPPING', wp=wp,
                        note=f'could not reach row entry (status={status_name}), '
                             f'elapsed={self._elapsed_since(row_start):.1f}s')
                    self.get_logger().error(
                        f'Row {row.id}: failed to reach entry -- skipping')
                    break

            # Proactively check the corridor, then drive it.
            if reached_entry:
                time.sleep(self._post_turn_settle_sec)
                if not self.row_is_clear(field.endpoint_x(entry_side), exit_wp):
                    row_ok = False
                    self.publish_status(
                        row.id, last_index, last_index, 'ROW_BLOCKED_SKIPPING', wp=exit_wp,
                        note=f'proactive: planner reports the row corridor blocked, '
                             f'elapsed={self._elapsed_since(row_start):.1f}s')
                    self.get_logger().warn(
                        f'Row {row.id} looks blocked from the entry -- skipping without entering')
                else:
                    self.publish_status(row.id, last_index, last_index, 'ROW_CHECK_CLEAR', wp=exit_wp,
                                        note='proactive: planner reports the row corridor open')
                    succeeded, status_name, attempts = self.drive_to_waypoint(
                        exit_wp, row.id, last_index, last_index)
                    if not succeeded:
                        row_ok = False
                        self.publish_status(
                            row.id, last_index, last_index, 'ROW_FAILED_SKIPPING', wp=exit_wp,
                            note=f'reactive: blocked mid-row (status={status_name} '
                                 f'after {attempts} attempt(s)), '
                                 f'elapsed={self._elapsed_since(row_start):.1f}s')
                        self.get_logger().error(
                            f'Row {row.id} blocked mid-corridor -- turning around and skipping')
                        self.back_out_of_row(row.id, last_index, last_index, approach[-1])

            # A completed row crosses sides; a skipped row stays on entry_side.
            if row_ok:
                self.rows_completed += 1
                current_side = other_side(entry_side)
                self.publish_status(row.id, last_index, last_index, 'ROW_COMPLETE',
                                    wp=exit_wp,
                                    note=f'elapsed={self._elapsed_since(row_start):.1f}s')
                prev_yaw = 0.0 if entry_side == WEST else pi
            else:
                self.rows_failed += 1
                prev_yaw = pi if entry_side == WEST else 0.0
            prev_y = row.y

        self.publish_status(
            None, None, None, 'MISSION_COMPLETE',
            note=f'rows_completed={self.rows_completed} rows_failed={self.rows_failed}')


# Entry point: init rclpy, run the mission once, then shut down (or, if
# spin_after_mission is set, stay alive until an external shutdown/SIGINT).
def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        node.run_mission()
        if node._spin_after_mission:
            # One-shot mission done; hand lifetime control to whoever launched
            # us (they SIGINT/shutdown to stop us) rather than self-exiting.
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()