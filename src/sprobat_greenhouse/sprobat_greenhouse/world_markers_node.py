"""Publishes a visualization_msgs/MarkerArray showing Gazebo's static world
geometry, any runtime-spawned recovery-demo obstacles, and the robot's real
Nav2 footprint, so Foxglove's 3D panel -- which can already show live Nav2
topics (map/TF/costmap/scan/plan) but has no way to show Gazebo's own world
-- shows the full picture. See world_markers.py for the marker content
itself (kept pure/importable there for unit testing without a live ROS
graph); this node is just the thin publishing/timing wrapper around it.

    ros2 run sprobat_greenhouse world_markers_node
    ros2 launch sprobat_greenhouse greenhouse_bringup.launch.py   # wired in by default
"""
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import MarkerArray

from sprobat_greenhouse.obstacles import parse_obstacle_positions
from sprobat_greenhouse.world_markers import build_marker_array

MARKERS_TOPIC = '/greenhouse/markers'


class WorldMarkersNode(Node):

    def __init__(self):
        super().__init__('world_markers_node')

        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('robot_footprint_frame', 'base_footprint')
        self.declare_parameter('obstacles', '')
        self.declare_parameter('spawn_obstacle', False)
        self.declare_parameter('obstacle_x', 3.0)
        self.declare_parameter('obstacle_y', 1.5)
        # Matches greenhouse_bringup.launch.py's OBSTACLE_SPAWN_DELAY_SEC,
        # passed in from there when launched normally -- the 20.0 default
        # here only matters when running this node standalone.
        self.declare_parameter('obstacle_spawn_delay_sec', 20.0)
        # Static geometry (walls, footprint) doesn't change, but
        # re-publishing periodically -- instead of a single latched publish
        # -- means a Foxglove tab opened after bring-up still sees it
        # immediately, with no TRANSIENT_LOCAL QoS to coordinate.
        self.declare_parameter('publish_period_sec', 2.0)

        self._frame_id = self.get_parameter('frame_id').value
        self._footprint_frame = self.get_parameter('robot_footprint_frame').value
        self._obstacle_pairs = parse_obstacle_positions(
            self.get_parameter('obstacles').value,
            spawn_obstacle=self.get_parameter('spawn_obstacle').value,
            obstacle_x=self.get_parameter('obstacle_x').value,
            obstacle_y=self.get_parameter('obstacle_y').value,
        )
        publish_period = float(self.get_parameter('publish_period_sec').value)
        spawn_delay = float(self.get_parameter('obstacle_spawn_delay_sec').value)
        self._lifetime_sec = publish_period * 3.0  # auto-expire if this node dies

        self._show_obstacles = not self._obstacle_pairs
        self._obstacle_reveal_timer = None
        if self._obstacle_pairs:
            self._obstacle_reveal_timer = self.create_timer(spawn_delay, self._reveal_obstacles)

        self._publisher = self.create_publisher(MarkerArray, MARKERS_TOPIC, 10)
        self._publish_timer = self.create_timer(publish_period, self._publish_markers)
        self._publish_markers()  # first frame immediately, don't wait a full period

        self.get_logger().info(
            f'publishing world/obstacle/footprint markers on {MARKERS_TOPIC} '
            f'({len(self._obstacle_pairs)} obstacle(s), revealed after {spawn_delay:.1f}s)')

    def _reveal_obstacles(self):
        self._show_obstacles = True
        self._obstacle_reveal_timer.cancel()
        self.get_logger().info('obstacle markers now visible (matching runtime spawn timing)')

    def _publish_markers(self):
        stamp = self.get_clock().now().to_msg()
        array = build_marker_array(
            world_frame_id=self._frame_id,
            footprint_frame_id=self._footprint_frame,
            stamp=stamp,
            obstacle_pairs=self._obstacle_pairs,
            show_obstacles=self._show_obstacles,
            lifetime_sec=self._lifetime_sec,
        )
        self._publisher.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = WorldMarkersNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
