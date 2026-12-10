"""
start_all.launch.py
════════════════════════════════════════════════════════════
Single command: ros2 launch smart_cart_behaviour start_all.launch.py

Headless (no Gazebo window, no RViz):
  ros2 launch smart_cart_behaviour start_all.launch.py gui:=false

Follow controller (default breadcrumb = follow the user's trail with a
P controller; mpc = same trail tracked by model predictive control;
direct = drive straight at the user):
  ros2 launch smart_cart_behaviour start_all.launch.py follower:=mpc
Tuning: config/follower.yaml (ROS parameters of the follower node)

Drive layer (default gz = gz-sim DiffDrive plugin; ros2_control =
diff_drive_controller through gz_ros2_control):
  ros2 launch smart_cart_behaviour start_all.launch.py drive:=ros2_control

Sensor layout (default basket = LiDAR in the basket, ultrasonic at the
front; bumper = LiDAR in the front bumper, ultrasonic at the rear):
  ros2 launch smart_cart_behaviour start_all.launch.py sensor_layout:=bumper
Goods in the basket (to see what they hide from the LiDAR):
  ros2 launch smart_cart_behaviour start_all.launch.py basket_load:=true

Localization (default wheel = odom -> base_link from wheel odometry only;
ekf = wheel odometry + IMU gyro fused by robot_localization, which is
then the only publisher of odom -> base_link):
  ros2 launch smart_cart_behaviour start_all.launch.py localization:=ekf
Slippery driven wheels (to test the EKF): drive_mu:=0.3

UWB blocked by shelves (non line of sight, extra range in metres):
  ros2 launch smart_cart_behaviour start_all.launch.py nlos:=0.3

Without the 3 random pedestrians (controlled tests):
  ros2 launch smart_cart_behaviour start_all.launch.py random_people:=false

After launch completes, open a second terminal:
  ros2 run smart_cart_behaviour teleop_person_node

Controls:
  W/S    move person forward/backward
  A/D    turn person left/right
  1      remote STOP   - cart stops
  2      remote FOLLOW - cart follows person
  3      remote IDLE   - cart standby
  4      remote SUMMON - cart drives to the person (experimental)
  +/-    person speed
  ESC    quit
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EqualsSubstitution, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# ── Random pedestrian config - spawns are used by both Gazebo and the ROS node
# (ns, spawn_x, spawn_y, initial_yaw)
RANDOM_PEOPLE = [
    ('random_person',   '0.0',  '-3.5', '1.5708'),   # right outer aisle
    ('random_person_2', '-3.0',  '4.0', '0.0'),       # left outer area
    ('random_person_3', '9.0',   '0.0', '3.14159'),   # main aisle (shelf B area)
]


def generate_launch_description():

    desc_pkg = get_package_share_directory('smart_cart_description')
    gz_pkg   = get_package_share_directory('smart_cart_gazebo')

    xacro_file      = os.path.join(desc_pkg, 'urdf',   'smart_cart.urdf.xacro')
    world_file      = os.path.join(gz_pkg,   'worlds', 'supermarket.sdf')
    person_sdf_file = os.path.join(gz_pkg,   'models', 'person_actor.sdf')
    rp_sdf_file     = os.path.join(gz_pkg,   'models', 'random_person.sdf')
    bridge_config   = os.path.join(gz_pkg,   'config', 'ros_gz_bridge.yaml')
    controllers     = os.path.join(gz_pkg,   'config', 'controllers.yaml')
    ekf_config      = os.path.join(gz_pkg,   'config', 'ekf.yaml')
    rviz_config     = os.path.join(gz_pkg,   'config', 'smart_cart.rviz')
    follower_config = os.path.join(get_package_share_directory('smart_cart_behaviour'),
                                   'config', 'follower.yaml')

    # Read the single SDF template once; substitute model name at spawn time
    with open(rp_sdf_file, 'r') as f:
        rp_sdf_template = f.read()

    def rp_sdf(ns):
        """Return SDF string with 'random_person' replaced by the given namespace."""
        return rp_sdf_template.replace('random_person', ns)

    gui = LaunchConfiguration('gui')
    follower = LaunchConfiguration('follower')
    random_people = LaunchConfiguration('random_people')
    person_filter = LaunchConfiguration('person_filter')
    drive = LaunchConfiguration('drive')
    nlos = LaunchConfiguration('nlos')
    sensor_layout = LaunchConfiguration('sensor_layout')
    basket_load = LaunchConfiguration('basket_load')
    localization = LaunchConfiguration('localization')
    drive_mu = LaunchConfiguration('drive_mu')
    use_ekf = EqualsSubstitution(localization, 'ekf')
    use_ros2_control = EqualsSubstitution(drive, 'ros2_control')
    bumper = EqualsSubstitution(sensor_layout, 'bumper')

    robot_urdf = ParameterValue(
        Command(['xacro ', xacro_file, ' drive:=', drive,
                 ' controllers_file:=', controllers,
                 ' sensor_layout:=', sensor_layout, ' basket_load:=', basket_load,
                 ' odom_tf:=', PythonExpression(["'false' if '", localization,
                                                 "' == 'ekf' else 'true'"]),
                 ' drive_mu:=', drive_mu]),
        value_type=str)

    return LaunchDescription([

        DeclareLaunchArgument(
            'gui', default_value='true',
            description='false = Gazebo server only (headless) and no RViz'),

        DeclareLaunchArgument(
            'follower', default_value='breadcrumb', choices=['breadcrumb', 'lqr', 'mpc', 'direct'],
            description="breadcrumb = follow the user's trail (P control), "
                        'lqr = follow the trail with LQR steering, '
                        'mpc = follow the trail with MPC, '
                        'direct = drive straight at the user'),

        DeclareLaunchArgument(
            'drive', default_value='gz', choices=['gz', 'ros2_control'],
            description='gz = gz-sim DiffDrive plugin, '
                        'ros2_control = diff_drive_controller via gz_ros2_control'),

        DeclareLaunchArgument(
            'sensor_layout', default_value='basket', choices=['basket', 'bumper'],
            description='basket = LiDAR in the basket (360 deg), ultrasonic at the front; '
                        'bumper = LiDAR in the front bumper (270 deg), ultrasonic at the rear'),

        DeclareLaunchArgument(
            'basket_load', default_value='false', choices=['true', 'false'],
            description='true = a box of goods in the basket'),

        # Start poses (world frame). Nothing on the cart uses them: UWB is
        # relative to the cart and odom starts at the cart's own spawn pose
        DeclareLaunchArgument('cart_x', default_value='-8.0'),
        DeclareLaunchArgument('cart_y', default_value='0.0'),
        DeclareLaunchArgument('cart_yaw', default_value='0.0'),
        DeclareLaunchArgument('person_x', default_value='-6.0'),
        DeclareLaunchArgument('person_y', default_value='0.0'),
        DeclareLaunchArgument('person_yaw', default_value='0.0'),

        DeclareLaunchArgument(
            'localization', default_value='wheel', choices=['wheel', 'ekf'],
            description='wheel = odom -> base_link from wheel odometry, '
                        'ekf = wheel odometry + IMU fused by robot_localization'),

        DeclareLaunchArgument(
            'drive_mu', default_value='1.0',
            description='friction of the driven wheels (lower = they slip)'),

        DeclareLaunchArgument(
            'nlos', default_value='0.0',
            description='UWB range added when a shelf blocks anchor -> tag [m] (0 = off)'),

        DeclareLaunchArgument(
            'random_people', default_value='true',
            description='false = do not spawn the 3 random pedestrians'),

        DeclareLaunchArgument(
            'person_filter', default_value='rw', choices=['rw', 'cv'],
            description='breadcrumb follower: Kalman model of the user, '
                        'rw = random walk, cv = constant velocity'),

        LogInfo(msg='━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━'),
        LogInfo(msg='  Smart Cart Simulation - UWB + LiDAR Follow-Me'),
        LogInfo(msg='  Cart starts IDLE. Run teleop in a second terminal.'),
        LogInfo(msg='━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━'),

        # ── t=0  Gazebo ──────────────────────────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('ros_gz_sim'),
                    'launch', 'gz_sim.launch.py'
                )
            ),
            launch_arguments={
                'gz_args': PythonExpression([
                    f"'-r {world_file}' + ('' if '", gui,
                    "' == 'true' else ' -s --headless-rendering')"]),
                'on_exit_shutdown': 'true',
            }.items(),
        ),

        # ── t=0  Robot State Publisher ───────────────────────────────────
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_urdf,
                         'use_sim_time': True}],
        ),

        # ── t=6  Spawn smart cart ────────────────────────────────────────
        TimerAction(period=6.0, actions=[
            LogInfo(msg='[1/5] Spawning Smart Cart...'),
            Node(
                package='ros_gz_sim', executable='create',
                name='spawn_smart_cart',
                arguments=[
                    '-name', 'smart_cart',
                    '-topic', '/robot_description',
                    '-x', LaunchConfiguration('cart_x'), '-y', LaunchConfiguration('cart_y'),
                    '-z', '0.20',
                    '-R', '0.0', '-P', '0.0', '-Y', LaunchConfiguration('cart_yaw'),
                ],
                output='screen',
            ),
        ]),

        # ── t=7  Spawn main person ───────────────────────────────────────
        TimerAction(period=7.0, actions=[
            LogInfo(msg='[2/5] Spawning person actor...'),
            Node(
                package='ros_gz_sim', executable='create',
                name='spawn_person',
                arguments=[
                    '-name', 'person',
                    '-file', person_sdf_file,
                    '-x', LaunchConfiguration('person_x'),
                    '-y', LaunchConfiguration('person_y'), '-z', '0.12',
                    '-R', '0.0', '-P', '0.0', '-Y', LaunchConfiguration('person_yaw'),
                ],
                output='screen',
            ),
        ]),

        # ── t=8  Spawn 3 random pedestrians (same SDF, substituted name) ──
        TimerAction(period=8.0, actions=[
            LogInfo(msg='[2b/5] Spawning 3 random pedestrians...'),
            *[
                Node(
                    package='ros_gz_sim', executable='create',
                    name=f'spawn_{ns}',
                    arguments=[
                        '-name', ns,
                        '-string', rp_sdf(ns),
                        '-x', sx, '-y', sy, '-z', '0.12',
                        '-R', '0.0', '-P', '0.0', '-Y', yaw,
                    ],
                    output='screen',
                    condition=IfCondition(random_people),
                )
                for (ns, sx, sy, yaw) in RANDOM_PEOPLE
            ],
        ]),

        # ── t=9  ROS-Gz bridge (+ ros2_control controllers) ──────────────
        # With drive:=ros2_control the gz /odom, /tf, /joint_states, /cmd_vel
        # topics of the bridge stay silent (no DiffDrive plugin); the
        # controllers publish /odom, /tf and /joint_states instead
        TimerAction(period=9.0, actions=[
            LogInfo(msg='[3/5] Starting ROS-Gz bridge...'),
            Node(
                package='ros_gz_bridge', executable='parameter_bridge',
                name='ros_gz_bridge', output='screen',
                parameters=[{'config_file': bridge_config}],
            ),
            *[
                Node(
                    package='controller_manager', executable='spawner',
                    arguments=[ctrl, '--controller-manager-timeout', '60'],
                    output='screen',
                    condition=IfCondition(use_ros2_control),
                )
                for ctrl in ('joint_state_broadcaster', 'diff_drive_controller')
            ],
        ]),

        # ── t=9  EKF: wheel odometry + IMU -> odom -> base_link ──────────
        # (localization:=ekf; the drive layer then publishes on /wheel_tf)
        TimerAction(period=9.0, actions=[
            Node(
                package='smart_cart_navigation',
                executable='sensor_covariance_node',
                name='sensor_covariance_node',
                output='screen',
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(use_ekf),
            ),
            Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_filter_node',
                output='screen',
                parameters=[ekf_config],
                condition=IfCondition(use_ekf),
            ),
        ]),

        # ── t=10  All ROS 2 nodes ────────────────────────────────────────
        TimerAction(period=10.0, actions=[
            LogInfo(msg='[4/5] Starting all nodes...'),

            # Obstacle stop (safety layer)
            Node(
                package='smart_cart_behaviour',
                executable='obstacle_stop_node',
                name='obstacle_stop_node',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'stamped_output': ParameterValue(use_ros2_control, value_type=bool),
                    'rear_sensors': ParameterValue(bumper, value_type=bool),
                    'lidar_x': ParameterValue(
                        PythonExpression(['0.40 if "', sensor_layout, '" == "bumper" else 0.25']),
                        value_type=float),
                }],
            ),

            # Follow-Me: one of the two controllers (launch arg `follower`)
            Node(
                package='smart_cart_behaviour',
                executable='follow_me_breadcrumb_node',
                name='follow_me_breadcrumb_node',
                output='screen',
                parameters=[follower_config,
                            {'use_sim_time': True, 'person_filter': person_filter}],
                condition=IfCondition(EqualsSubstitution(follower, 'breadcrumb')),
            ),
            Node(
                package='smart_cart_behaviour',
                executable='follow_me_lqr_node',
                name='follow_me_lqr_node',
                output='screen',
                parameters=[follower_config,
                            {'use_sim_time': True, 'person_filter': person_filter}],
                condition=IfCondition(EqualsSubstitution(follower, 'lqr')),
            ),
            Node(
                package='smart_cart_behaviour',
                executable='follow_me_mpc_node',
                name='follow_me_mpc_node',
                output='screen',
                parameters=[follower_config,
                            {'use_sim_time': True, 'person_filter': person_filter}],
                condition=IfCondition(EqualsSubstitution(follower, 'mpc')),
            ),
            Node(
                package='smart_cart_behaviour',
                executable='follow_me_node',
                name='follow_me_node',
                output='screen',
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(EqualsSubstitution(follower, 'direct')),
            ),

            # Summon mode ("come to me", experimental): drives in mode SUMMON
            Node(
                package='smart_cart_behaviour',
                executable='summon_node',
                name='summon_node',
                output='screen',
                parameters=[follower_config, {'use_sim_time': True}],
            ),

            # Navigation state machine
            Node(
                package='smart_cart_navigation',
                executable='navigation_node',
                name='navigation_node',
                output='screen',
                parameters=[{
                    'use_sim_time':    False,
                    'mode':            'idle',
                    'target_timeout':  5.0,
                }],
            ),

            # 3 random pedestrian walkers - one node instance per pedestrian
            *[
                Node(
                    package='smart_cart_behaviour',
                    executable='random_person_node',
                    name=f'{ns}_node',
                    output='screen',
                    parameters=[{
                        'use_sim_time': False,
                        'person_ns':    ns,
                    }],
                    condition=IfCondition(random_people),
                )
                for (ns, sx, sy, yaw) in RANDOM_PEOPLE
            ],

            # UWB simulator (trilateration via odometry)
            Node(
                package='smart_cart_navigation',
                executable='uwb_simulator_node',
                name='uwb_simulator_node',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'nlos_bias_m': ParameterValue(nlos, value_type=float),
                    'world_file': world_file,
                }],
            ),
        ]),

        # ── t=11  RViz2 ──────────────────────────────────────────────────
        TimerAction(period=11.0, actions=[
            Node(
                package='rviz2', executable='rviz2', name='rviz2',
                output='screen',
                arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(gui),
            ),
        ]),

        # ── t=12  Instructions ───────────────────────────────────────────
        TimerAction(period=12.0, actions=[
            LogInfo(msg='━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━'),
            LogInfo(msg='  READY. Open a new terminal and run:'),
            LogInfo(msg='  ros2 run smart_cart_behaviour teleop_person_node'),
            LogInfo(msg='  W/S=move  A/D=turn  2=FOLLOW  1=STOP  3=IDLE  4=SUMMON'),
            LogInfo(msg='━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━'),
        ]),

    ])
