"""Single launch file: Gazebo greenhouse world + TurtleBot3 + Nav2.

    ros2 launch sprobat_greenhouse greenhouse_bringup.launch.py
    ros2 launch sprobat_greenhouse greenhouse_bringup.launch.py obstacles:="3.0,1.5"
    ros2 launch sprobat_greenhouse greenhouse_bringup.launch.py obstacles:="1.0,0.5;5.0,2.5"

Obstacles for the recovery/skip demo are spawned at runtime (not baked into the
world/map) so Nav2 has no prior knowledge of them, exactly like a real,
unexpected blockage. Pass any number as "x,y" pairs via `obstacles:=`; each is a
box dropped into the field a few seconds after bring-up. `spawn_obstacle:=true`
is kept as a shortcut for a single box at (obstacle_x, obstacle_y), default the
middle of row 2.

Handy positions (row centrelines y = 0.5 / 1.5 / 2.5, rows span x=[0,6]):
    obstacles:="3.0,1.5"            # mid row 2
    obstacles:="1.0,0.5"            # near the west end of row 1
    obstacles:="1.0,0.5;5.0,2.5"    # rows 1 and 3 blocked, row 2 open

No host X server / DISPLAY setup is needed for any of this: gzserver's sensor
rendering always runs headless against an internal Xvfb virtual display --
see README "Viewing the sim".
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from sprobat_greenhouse.obstacles import parse_obstacle_positions

# Gazebo classic install prefix in this image (holds the built-in sun/
# ground_plane models and media). Kept as a constant so the model/resource
# path fix-up below stays readable.
GAZEBO_SYSTEM_PREFIX = '/usr/share/gazebo-11'


def _fix_gazebo_model_env():
    """Point sun/ground_plane at the local install and disable Gazebo's dead
    online model DB, so gzserver doesn't stall waiting on a network fetch and
    miss spawn_turtlebot3's 30 s window. Mutates os.environ directly (not
    launch's SetEnvironmentVariable) since gzserver.launch.py reads these vars
    from os.environ at include time, before any launch-context override would
    apply."""
    os.environ['GAZEBO_MODEL_DATABASE_URI'] = ''
    for var, entry in (
        ('GAZEBO_MODEL_PATH', f'{GAZEBO_SYSTEM_PREFIX}/models'),
        ('GAZEBO_RESOURCE_PATH', GAZEBO_SYSTEM_PREFIX),
    ):
        existing = [p for p in os.environ.get(var, '').split(os.pathsep) if p]
        if entry not in existing:
            os.environ[var] = os.pathsep.join([entry, *existing])


# Obstacle spawn is delayed so it's genuinely unexpected to Nav2 (not in the
# static map); world_markers_node is told the same number so its obstacle
# markers appear at roughly the same wall-clock time as the real Gazebo box.
OBSTACLE_SPAWN_DELAY_SEC = 20.0


def generate_launch_description():
    # Resolve sun/ground_plane locally and disable the dead online model DB
    # before any gazebo launch include reads os.environ (see the helper's
    # docstring -- without this gzserver stalls and the robot never spawns).
    _fix_gazebo_model_env()

    # Internal virtual display for gzserver's GL rendering -- not a GUI, no
    # host X server involved. Burger's lidar is ODE raycasting and doesn't
    # need it, but kept as a cheap, known-safe standby (confirmed in testing:
    # tearing the render engine down entirely hung a live spawn_entity call).
    # Keyed off this process's PID so concurrent bring-ups in the same shared
    # devcontainer get independent displays instead of colliding.
    xvfb_display = f':{100 + os.getpid() % 400}'

    pkg_share = get_package_share_directory('sprobat_greenhouse')
    tb3_gazebo_dir = get_package_share_directory('turtlebot3_gazebo')
    gazebo_ros_dir = get_package_share_directory('gazebo_ros')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    world = os.path.join(pkg_share, 'worlds', 'greenhouse.world')
    default_map = os.path.join(pkg_share, 'maps', 'greenhouse.yaml')
    default_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    obstacle_sdf = os.path.join(pkg_share, 'worlds', 'obstacle_box.sdf')

    use_sim_time = LaunchConfiguration('use_sim_time')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')

    declare_args = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        # Start in the headland just before row 1 (row 1 centreline y=0.5).
        DeclareLaunchArgument('x_pose', default_value='-1.0'),
        DeclareLaunchArgument('y_pose', default_value='0.5'),
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('params_file', default_value=default_params),
        # Recovery/skip demo obstacles. Either give an explicit list...
        DeclareLaunchArgument(
            'obstacles', default_value='',
            description='Semicolon/space-separated "x,y" box positions, e.g. "3.0,1.5;2.0,2.5".'),
        # ...or use the single-box shortcut.
        DeclareLaunchArgument('spawn_obstacle', default_value='false',
                              description='Shortcut: spawn one box at (obstacle_x, obstacle_y).'),
        DeclareLaunchArgument('obstacle_x', default_value='3.0'),
        DeclareLaunchArgument('obstacle_y', default_value='1.5'),
        DeclareLaunchArgument('foxglove', default_value='true',
                              description='foxglove_bridge for browser-based Nav2/topic visualization.'),
    ]

    xvfb_env = [
        SetEnvironmentVariable('DISPLAY', xvfb_display),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        SetEnvironmentVariable('QT_X11_NO_MITSHM', '1'),
    ]
    xvfb_cmd = ExecuteProcess(
        cmd=['Xvfb', xvfb_display, '-screen', '0', '1280x1024x24', '-nolisten', 'tcp'],
        output='screen',
    )

    # Xvfb needs a moment to be accepting connections before anything tries
    # to render into it.
    gzserver_cmd = TimerAction(
        period=2.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(gazebo_ros_dir, 'launch', 'gzserver.launch.py')
                ),
                launch_arguments={'world': world}.items()
            ),
        ],
    )

    foxglove_bridge_cmd = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('foxglove')),
    )

    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo_dir, 'launch', 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    spawn_turtlebot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo_dir, 'launch', 'spawn_turtlebot3.launch.py')
        ),
        launch_arguments={'x_pose': x_pose, 'y_pose': y_pose}.items()
    )

    # Give Gazebo/the robot a few seconds to finish spawning before Nav2
    # (map_server/AMCL/controller/BT navigator) comes up and starts looking
    # for TF and /scan.
    nav2_bringup_cmd = TimerAction(
        period=8.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
                ),
                launch_arguments={
                    'map': map_yaml,
                    'use_sim_time': use_sim_time,
                    'params_file': params_file,
                    'autostart': 'true',
                }.items()
            )
        ]
    )

    def spawn_obstacles_and_markers(context):
        """Parse the `obstacles` arg (or the single-box shortcut) into one
        delayed spawn_entity Node per box, plus world_markers_node -- which
        draws matching MarkerArray boxes for the same list, on the same
        delay, so Foxglove's view always agrees with what Gazebo actually
        spawns."""
        raw = LaunchConfiguration('obstacles').perform(context)
        spawn_flag = LaunchConfiguration('spawn_obstacle').perform(context).lower() in ('true', '1')
        ox = float(LaunchConfiguration('obstacle_x').perform(context))
        oy = float(LaunchConfiguration('obstacle_y').perform(context))
        pairs = parse_obstacle_positions(raw, spawn_obstacle=spawn_flag, obstacle_x=ox, obstacle_y=oy)

        spawn_nodes = [
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-file', obstacle_sdf,
                    '-entity', f'row_blockage_{i}',
                    '-x', str(bx), '-y', str(by), '-z', '0.2',
                ],
                output='screen',
            )
            for i, (bx, by) in enumerate(pairs)
        ]

        actions = []
        if spawn_nodes:
            # Spawn ~20 s in, well after Nav2 is up, so the blockage is
            # genuinely unexpected (not in the static map).
            actions.append(TimerAction(period=OBSTACLE_SPAWN_DELAY_SEC, actions=spawn_nodes))

        # Plain Python values here (not LaunchConfiguration substitutions) --
        # deliberately, so an empty `obstacles` string is passed through as
        # an actual empty ROS string parameter rather than going through
        # launch_ros's substitution->YAML type inference (which turns an
        # empty string into None).
        actions.append(Node(
            package='sprobat_greenhouse',
            executable='world_markers_node',
            name='world_markers_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'obstacles': raw,
                'spawn_obstacle': spawn_flag,
                'obstacle_x': ox,
                'obstacle_y': oy,
                'obstacle_spawn_delay_sec': OBSTACLE_SPAWN_DELAY_SEC,
            }],
        ))
        return actions

    ld = LaunchDescription(declare_args)
    for action in (
        *xvfb_env, xvfb_cmd,
        gzserver_cmd, robot_state_publisher_cmd, spawn_turtlebot_cmd,
        nav2_bringup_cmd, foxglove_bridge_cmd,
        OpaqueFunction(function=spawn_obstacles_and_markers),
    ):
        ld.add_action(action)
    return ld
