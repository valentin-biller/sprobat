"""Parse the `obstacles` launch/node parameter into a list of (x, y) box
positions.

Shared by greenhouse_bringup.launch.py (which spawns one gazebo_ros
spawn_entity.py per box) and world_markers_node (which publishes a matching
MarkerArray marker per box), so the two are guaranteed to agree on what "the
obstacle list" means for a given bring-up -- no duplicated parsing logic to
drift apart.

Kept free of rclpy/launch so it's unit-testable without a ROS runtime -- see
test/test_obstacles.py.
"""
from typing import List, Tuple


def parse_obstacle_positions(raw: str, spawn_obstacle: bool = False,
                              obstacle_x=0.0, obstacle_y=0.0) -> List[Tuple[float, float]]:
    """Parse a "x,y;x,y ..." string (semicolon- and/or whitespace-separated)
    into a list of (x, y) float pairs. Malformed tokens (not exactly one
    comma) are silently skipped.

    If `raw` is empty/blank and `spawn_obstacle` is true, falls back to the
    single-box shortcut (obstacle_x, obstacle_y) -- mirrors
    greenhouse_bringup.launch.py's `spawn_obstacle:=true` shortcut arg.
    `obstacle_x`/`obstacle_y` accept either a float or a numeric string (the
    latter matches what LaunchConfiguration(...).perform(context) returns).
    """
    raw = (raw or '').strip()
    pairs = []
    if raw:
        for token in raw.replace(';', ' ').split():
            xy = token.split(',')
            if len(xy) == 2:
                pairs.append((float(xy[0]), float(xy[1])))
    elif spawn_obstacle:
        pairs.append((float(obstacle_x), float(obstacle_y)))
    return pairs
