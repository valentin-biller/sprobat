"""Build visualization_msgs/MarkerArray content for Foxglove's 3D panel.

Foxglove can render live Nav2 topics (map/TF/costmap/scan/plan) but has
nothing that shows Gazebo's own world geometry -- ros_gz_bridge doesn't
bridge Marker/MarkerArray, and that tooling is Gazebo-Sim-only anyway (this
project stays on Gazebo Classic). This module builds three categories of
marker, each transcribed from the one place in this repo that already
authoritatively owns those numbers, so the visualization can never silently
drift from what Gazebo/Nav2 actually use:

* world walls    -- worlds/greenhouse.world's <model> boxes (static).
* obstacles       -- worlds/obstacle_box.sdf's box size/colour, at whatever
                     (x, y) positions this run's `obstacles` parameter asks
                     for (see obstacles.py).
* robot footprint -- config/nav2_params.yaml's `footprint` polygon (the
                     exact square Nav2 itself plans/collision-checks
                     against), drawn attached to `base_footprint` with
                     `frame_locked=True` so it tracks the robot live.

Kept free of rclpy Node/Publisher machinery -- just pure functions building
message objects -- so it's unit-testable without a live ROS graph (only the
message packages need to be importable, not an active rclpy context). See
test/test_world_markers.py.
"""
from dataclasses import dataclass
from math import cos, sin
from typing import List, Tuple

from builtin_interfaces.msg import Duration, Time
from geometry_msgs.msg import Point, Vector3
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

# -- world walls -----------------------------------------------------------
# Transcribed directly from worlds/greenhouse.world's <model> blocks (all
# static boxes). Must be kept in sync by hand if that world file changes --
# same "must mirror" relationship scripts/generate_map.py already has with
# it for maps/greenhouse.yaml.
BOUNDARY_COLOR = (0.6, 0.4, 0.2, 1.0)
CROP_ROW_COLOR = (0.1, 0.5, 0.1, 1.0)


@dataclass(frozen=True)
class Wall:
    name: str
    x: float
    y: float
    z: float
    yaw: float
    size_x: float
    size_y: float
    size_z: float
    color: Tuple[float, float, float, float]


WORLD_WALLS: List[Wall] = [
    Wall('boundary_south', 3.0, -0.5, 0.25, 0.0, 9.0, 0.08, 0.5, BOUNDARY_COLOR),
    Wall('boundary_north', 3.0, 3.5, 0.25, 0.0, 9.0, 0.08, 0.5, BOUNDARY_COLOR),
    Wall('boundary_west', -1.5, 1.5, 0.25, 1.5708, 4.0, 0.08, 0.5, BOUNDARY_COLOR),
    Wall('boundary_east', 7.5, 1.5, 0.25, 1.5708, 4.0, 0.08, 0.5, BOUNDARY_COLOR),
    Wall('crop_row_wall_0', 3.0, 0.0, 0.25, 0.0, 6.0, 0.08, 0.5, CROP_ROW_COLOR),
    Wall('crop_row_wall_1', 3.0, 1.0, 0.25, 0.0, 6.0, 0.08, 0.5, CROP_ROW_COLOR),
    Wall('crop_row_wall_2', 3.0, 2.0, 0.25, 0.0, 6.0, 0.08, 0.5, CROP_ROW_COLOR),
    Wall('crop_row_wall_3', 3.0, 3.0, 0.25, 0.0, 6.0, 0.08, 0.5, CROP_ROW_COLOR),
]

# -- obstacle boxes ----------------------------------------------------------
# Transcribed from worlds/obstacle_box.sdf. OBSTACLE_Z matches the -z 0.2
# spawn_entity argument in greenhouse_bringup.launch.py's
# spawn_obstacles_and_markers() (box half-height, sitting on the ground).
OBSTACLE_SIZE = (0.3, 0.9, 0.4)
OBSTACLE_COLOR = (0.8, 0.1, 0.1, 1.0)
OBSTACLE_Z = 0.2

# -- robot footprint ---------------------------------------------------------
# Must exactly match config/nav2_params.yaml's `footprint` (local_costmap
# and global_costmap, currently identical): "[[0.038,0.089],[0.038,-0.089],
# [-0.102,-0.089],[-0.102,0.089]]" -- this is the actual polygon Nav2
# plans/collision-checks against, not a separately-eyeballed robot size.
ROBOT_FOOTPRINT_POINTS: List[Tuple[float, float]] = [
    (0.038, 0.089), (0.038, -0.089), (-0.102, -0.089), (-0.102, 0.089),
]
ROBOT_FOOTPRINT_COLOR = (1.0, 1.0, 0.0, 0.9)
ROBOT_FOOTPRINT_LINE_WIDTH = 0.03
ROBOT_FOOTPRINT_Z = 0.02


def _rgba(color: Tuple[float, float, float, float]) -> ColorRGBA:
    r, g, b, a = color
    return ColorRGBA(r=r, g=g, b=b, a=a)


def _yaw_to_quaternion_zw(yaw: float) -> Tuple[float, float]:
    """Matches mission_node.pose_from_waypoint's yaw->quaternion convention."""
    return sin(yaw / 2.0), cos(yaw / 2.0)


def build_wall_marker(wall: Wall, frame_id: str, marker_id: int, stamp: Time,
                       lifetime_sec: float = 0.0) -> Marker:
    qz, qw = _yaw_to_quaternion_zw(wall.yaw)
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp
    marker.ns = 'world_walls'
    marker.id = marker_id
    marker.type = Marker.CUBE
    marker.action = Marker.ADD
    marker.pose.position = Point(x=wall.x, y=wall.y, z=wall.z)
    marker.pose.orientation.z = qz
    marker.pose.orientation.w = qw
    marker.scale = Vector3(x=wall.size_x, y=wall.size_y, z=wall.size_z)
    marker.color = _rgba(wall.color)
    marker.frame_locked = False
    marker.lifetime = Duration(sec=int(lifetime_sec))
    return marker


def build_world_wall_markers(frame_id: str, stamp: Time, lifetime_sec: float = 0.0) -> List[Marker]:
    return [build_wall_marker(w, frame_id, i, stamp, lifetime_sec) for i, w in enumerate(WORLD_WALLS)]


def build_obstacle_marker(x: float, y: float, marker_id: int, frame_id: str, stamp: Time,
                           lifetime_sec: float = 0.0) -> Marker:
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp
    marker.ns = 'obstacles'
    marker.id = marker_id
    marker.type = Marker.CUBE
    marker.action = Marker.ADD
    marker.pose.position = Point(x=x, y=y, z=OBSTACLE_Z)
    marker.pose.orientation.w = 1.0
    marker.scale = Vector3(x=OBSTACLE_SIZE[0], y=OBSTACLE_SIZE[1], z=OBSTACLE_SIZE[2])
    marker.color = _rgba(OBSTACLE_COLOR)
    marker.frame_locked = False
    marker.lifetime = Duration(sec=int(lifetime_sec))
    return marker


def build_obstacle_markers(pairs: List[Tuple[float, float]], frame_id: str, stamp: Time,
                            lifetime_sec: float = 0.0) -> List[Marker]:
    return [build_obstacle_marker(x, y, i, frame_id, stamp, lifetime_sec) for i, (x, y) in enumerate(pairs)]


def build_robot_footprint_marker(frame_id: str, stamp: Time, lifetime_sec: float = 0.0) -> Marker:
    """LINE_STRIP outline of Nav2's exact footprint polygon, attached to the
    robot's own base frame with frame_locked=True so it tracks the robot's
    live pose via TF -- no manual position updates needed."""
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp
    marker.ns = 'robot_footprint'
    marker.id = 0
    marker.type = Marker.LINE_STRIP
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale = Vector3(x=ROBOT_FOOTPRINT_LINE_WIDTH, y=0.0, z=0.0)
    marker.color = _rgba(ROBOT_FOOTPRINT_COLOR)
    marker.frame_locked = True
    marker.lifetime = Duration(sec=int(lifetime_sec))
    closed = ROBOT_FOOTPRINT_POINTS + [ROBOT_FOOTPRINT_POINTS[0]]
    marker.points = [Point(x=px, y=py, z=ROBOT_FOOTPRINT_Z) for px, py in closed]
    return marker


def build_marker_array(world_frame_id: str, footprint_frame_id: str, stamp: Time,
                        obstacle_pairs: List[Tuple[float, float]],
                        show_obstacles: bool, lifetime_sec: float = 0.0) -> MarkerArray:
    """Assemble the full array published each cycle: world walls and the
    robot footprint always; obstacle markers only once `show_obstacles` is
    True (matching the real Gazebo spawn's delayed appearance)."""
    markers = build_world_wall_markers(world_frame_id, stamp, lifetime_sec)
    markers.append(build_robot_footprint_marker(footprint_frame_id, stamp, lifetime_sec))
    if show_obstacles:
        markers.extend(build_obstacle_markers(obstacle_pairs, world_frame_id, stamp, lifetime_sec))
    return MarkerArray(markers=markers)
