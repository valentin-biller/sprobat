import unittest

from sprobat_greenhouse.obstacles import parse_obstacle_positions


class TestParseObstaclePositions(unittest.TestCase):

    def test_empty_raw_and_no_shortcut_returns_empty(self):
        self.assertEqual(parse_obstacle_positions(''), [])

    def test_single_pair(self):
        self.assertEqual(parse_obstacle_positions('3.0,1.5'), [(3.0, 1.5)])

    def test_semicolon_separated_pairs(self):
        self.assertEqual(parse_obstacle_positions('1.0,0.5;5.0,2.5'), [(1.0, 0.5), (5.0, 2.5)])

    def test_whitespace_separated_pairs(self):
        self.assertEqual(parse_obstacle_positions('1.0,0.5 5.0,2.5'), [(1.0, 0.5), (5.0, 2.5)])

    def test_mixed_separators_and_surrounding_whitespace(self):
        self.assertEqual(parse_obstacle_positions('  1.0,0.5 ; 5.0,2.5  '), [(1.0, 0.5), (5.0, 2.5)])

    def test_malformed_token_without_comma_is_skipped(self):
        self.assertEqual(parse_obstacle_positions('badtoken;5.0,2.5'), [(5.0, 2.5)])

    def test_raw_takes_priority_over_spawn_obstacle_shortcut(self):
        pairs = parse_obstacle_positions('3.0,1.5', spawn_obstacle=True, obstacle_x=9.0, obstacle_y=9.0)
        self.assertEqual(pairs, [(3.0, 1.5)])

    def test_spawn_obstacle_shortcut_used_when_raw_empty(self):
        pairs = parse_obstacle_positions('', spawn_obstacle=True, obstacle_x=3.0, obstacle_y=1.5)
        self.assertEqual(pairs, [(3.0, 1.5)])

    def test_spawn_obstacle_false_and_raw_empty_returns_empty(self):
        self.assertEqual(
            parse_obstacle_positions('', spawn_obstacle=False, obstacle_x=3.0, obstacle_y=1.5), [])

    def test_obstacle_x_y_accept_string_inputs_like_launch_context(self):
        # LaunchConfiguration(...).perform(context) always returns strings.
        pairs = parse_obstacle_positions('', spawn_obstacle=True, obstacle_x='3.0', obstacle_y='1.5')
        self.assertEqual(pairs, [(3.0, 1.5)])


if __name__ == '__main__':
    unittest.main()
