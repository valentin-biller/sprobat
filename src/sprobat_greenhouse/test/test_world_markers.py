import unittest

from builtin_interfaces.msg import Time
from visualization_msgs.msg import Marker

from sprobat_greenhouse.world_markers import (
    OBSTACLE_COLOR,
    OBSTACLE_SIZE,
    ROBOT_FOOTPRINT_POINTS,
    WORLD_WALLS,
    build_marker_array,
    build_obstacle_marker,
    build_obstacle_markers,
    build_robot_footprint_marker,
    build_wall_marker,
    build_world_wall_markers,
)

STAMP = Time()


class TestWorldWallMarkers(unittest.TestCase):

    def test_eight_walls_transcribed_from_greenhouse_world(self):
        # 4 boundary walls + 4 crop-row walls -- see worlds/greenhouse.world.
        self.assertEqual(len(WORLD_WALLS), 8)

    def test_boundary_south_matches_world_file(self):
        wall = next(w for w in WORLD_WALLS if w.name == 'boundary_south')
        self.assertEqual((wall.x, wall.y, wall.z), (3.0, -0.5, 0.25))
        self.assertEqual(wall.yaw, 0.0)
        self.assertEqual((wall.size_x, wall.size_y, wall.size_z), (9.0, 0.08, 0.5))
        self.assertEqual(wall.color, (0.6, 0.4, 0.2, 1.0))

    def test_boundary_west_matches_world_file(self):
        wall = next(w for w in WORLD_WALLS if w.name == 'boundary_west')
        self.assertEqual((wall.x, wall.y, wall.z), (-1.5, 1.5, 0.25))
        self.assertAlmostEqual(wall.yaw, 1.5708)
        self.assertEqual((wall.size_x, wall.size_y, wall.size_z), (4.0, 0.08, 0.5))

    def test_crop_row_walls_at_y_0_1_2_3(self):
        crop_rows = sorted((w for w in WORLD_WALLS if w.name.startswith('crop_row_wall_')),
                            key=lambda w: w.y)
        self.assertEqual([w.y for w in crop_rows], [0.0, 1.0, 2.0, 3.0])
        for wall in crop_rows:
            self.assertEqual(wall.x, 3.0)
            self.assertEqual((wall.size_x, wall.size_y, wall.size_z), (6.0, 0.08, 0.5))
            self.assertEqual(wall.color, (0.1, 0.5, 0.1, 1.0))

    def test_wall_ids_are_stable_and_unique(self):
        ids = [m.id for m in build_world_wall_markers('map', STAMP)]
        self.assertEqual(ids, list(range(8)))
        self.assertEqual(len(set(ids)), 8)

    def test_wall_marker_uses_map_frame_and_ns(self):
        marker = build_wall_marker(WORLD_WALLS[0], 'map', 0, STAMP)
        self.assertEqual(marker.header.frame_id, 'map')
        self.assertEqual(marker.ns, 'world_walls')
        self.assertEqual(marker.type, Marker.CUBE)
        self.assertFalse(marker.frame_locked)


class TestObstacleMarkers(unittest.TestCase):

    def test_obstacle_size_and_color_match_obstacle_box_sdf(self):
        self.assertEqual(OBSTACLE_SIZE, (0.3, 0.9, 0.4))
        self.assertEqual(OBSTACLE_COLOR, (0.8, 0.1, 0.1, 1.0))

    def test_one_marker_per_pair_with_matching_ids(self):
        markers = build_obstacle_markers([(3.0, 1.5), (1.0, 0.5)], 'map', STAMP)
        self.assertEqual([m.id for m in markers], [0, 1])
        self.assertEqual([(m.pose.position.x, m.pose.position.y) for m in markers],
                         [(3.0, 1.5), (1.0, 0.5)])

    def test_obstacle_marker_scale_matches_sdf_box(self):
        marker = build_obstacle_marker(3.0, 1.5, 0, 'map', STAMP)
        self.assertEqual((marker.scale.x, marker.scale.y, marker.scale.z), OBSTACLE_SIZE)
        self.assertEqual(marker.ns, 'obstacles')

    def test_no_pairs_gives_no_markers(self):
        self.assertEqual(build_obstacle_markers([], 'map', STAMP), [])


class TestRobotFootprintMarker(unittest.TestCase):

    def test_footprint_points_match_nav2_params(self):
        # Must match config/nav2_params.yaml's footprint (local & global
        # costmap): "[[0.038,0.089],[0.038,-0.089],[-0.102,-0.089],[-0.102,0.089]]"
        self.assertEqual(ROBOT_FOOTPRINT_POINTS,
                         [(0.038, 0.089), (0.038, -0.089), (-0.102, -0.089), (-0.102, 0.089)])

    def test_marker_is_frame_locked_to_base_footprint(self):
        marker = build_robot_footprint_marker('base_footprint', STAMP)
        self.assertEqual(marker.header.frame_id, 'base_footprint')
        self.assertTrue(marker.frame_locked)
        self.assertEqual(marker.ns, 'robot_footprint')
        self.assertEqual(marker.type, Marker.LINE_STRIP)

    def test_outline_closes_the_loop(self):
        marker = build_robot_footprint_marker('base_footprint', STAMP)
        self.assertEqual(len(marker.points), 5)  # 4 corners + repeated first point
        first, last = marker.points[0], marker.points[-1]
        self.assertEqual((first.x, first.y), (last.x, last.y))


class TestBuildMarkerArray(unittest.TestCase):

    def test_obstacles_hidden_until_shown(self):
        array = build_marker_array('map', 'base_footprint', STAMP,
                                    obstacle_pairs=[(3.0, 1.5)], show_obstacles=False)
        self.assertNotIn('obstacles', {m.ns for m in array.markers})
        self.assertEqual(len(array.markers), 8 + 1)  # walls + footprint, no obstacle yet

    def test_obstacles_shown_once_revealed(self):
        array = build_marker_array('map', 'base_footprint', STAMP,
                                    obstacle_pairs=[(3.0, 1.5)], show_obstacles=True)
        self.assertIn('obstacles', {m.ns for m in array.markers})
        self.assertEqual(len(array.markers), 8 + 1 + 1)


if __name__ == '__main__':
    unittest.main()
