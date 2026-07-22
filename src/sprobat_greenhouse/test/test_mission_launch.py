import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import pytest


@pytest.mark.launch_test
def generate_test_description():
    mission_node = launch_ros.actions.Node(
        package='sprobat_greenhouse',
        executable='mission_node',
        name='mission_node',
        output='screen',
        parameters=[{'action_server_timeout_sec': 2.0, 'spin_after_mission': True}],
        additional_env={'ROS_LOCALHOST_ONLY': '1'},
    )
    return (
        launch.LaunchDescription([
            mission_node,
            launch_testing.actions.ReadyToTest(),
        ]),
        {'mission_node': mission_node},
    )


class TestMissionNodeReportsProgress(unittest.TestCase):

    def test_reports_progress_then_aborts(self, proc_output):
        proc_output.assertWaitFor('state=', timeout=10, stream='stderr')
        proc_output.assertWaitFor('MISSION_ABORTED', timeout=10, stream='stderr')


@launch_testing.post_shutdown_test()
class TestMissionNodeShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info, mission_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=mission_node)
