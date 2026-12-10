"""ROS 2 Jazzy / Gazebo Harmonic warehouse simulation launcher."""
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
import subprocess
import tempfile

from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess,
    TimerAction,
    RegisterEventHandler,
    DeclareLaunchArgument,
    EmitEvent
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node, LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState

from launch.events import matches_action, Shutdown
from lifecycle_msgs.msg import Transition


def generate_launch_description():

    root = Path(get_package_share_directory('amr_description'))

    urdf = root / 'urdf/amr.urdf'
    world = root / 'worlds/warehouse_world.sdf'
    config = root / 'config/slam_params.yaml'

    description = urdf.read_text()

    for path in (world, config):
        if not path.is_file():
            raise FileNotFoundError(path)

    temp = Path(tempfile.mkdtemp(prefix='amr_mapping_'))

    sdf = temp / 'robot.sdf'

    sdf.write_text(
        subprocess.check_output(
            ['gz', 'sdf', '-p', str(urdf)],
            text=True
        )
    )

    rviz_config = temp / 'mapping.rviz'

    rviz_config.write_text('''Panels:
  - Class: rviz_common/Displays
    Name: Displays
  - Class: nav2_rviz_plugins/Navigation 2
    Name: Navigation
Visualization Manager:
  Class: ""
  Global Options:
    Fixed Frame: map
  Displays:
    - Class: rviz_default_plugins/Map
      Name: Map
      Enabled: true
      Topic:
        Value: /map
        Reliability Policy: Reliable
        Durability Policy: Transient Local
    - Class: rviz_default_plugins/LaserScan
      Name: LaserScan
      Enabled: true
      Topic:
        Value: /scan
        Reliability Policy: Best Effort
    - Class: rviz_default_plugins/RobotModel
      Name: RobotModel
      Enabled: true
      Description Source: Topic
      Description Topic:
        Value: /robot_description
        Durability Policy: Transient Local
    - Class: rviz_default_plugins/TF
      Name: TF
      Enabled: false
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Scale: 30
      X: 0
      Y: 0
''')

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', '-v', '4', str(world)],
        output='screen'
    )

    gazebo_gui = ExecuteProcess(
        cmd=['gz', 'sim', '-g', '-v', '4'],
        output='screen'
    )

    spawn = ExecuteProcess(
        cmd=[
            'bash', '-c',
            '''for i in $(seq 1 60); do
              if gz service -l | grep -Fxq /world/warehouse_world/create; then
                result=$(gz service -s /world/warehouse_world/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 --req "$1")
                echo "$result"
                echo "$result" | grep -Eq 'data: true' && exit 0
                exit 1
              fi
              sleep 1
            done
            echo 'Warehouse creation service unavailable' >&2
            exit 1''',
            'spawn',
            f'sdf_filename: "{sdf}", name: "my_amr", pose: {{position: {{x: 0, y: 0, z: 0.2}}}}'
        ],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='warehouse_bridge',
        output='screen',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/model/my_amr/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/world/warehouse_world/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'
        ],
        remappings=[
            ('/model/my_amr/tf', '/tf'),
            ('/world/warehouse_world/clock', '/clock')
        ]
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': description,
            'use_sim_time': True
        }],
        output='screen'
    )

    jsp = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[{
            'robot_description': description,
            'use_sim_time': True
        }]
    )

    def static(name, child, x, z):

        return Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=name,
            arguments=[
                '--x', str(x),
                '--y', '0',
                '--z', str(z),
                '--roll', '0',
                '--pitch', '0',
                '--yaw', '0',
                '--frame-id', 'my_amr/base_link',
                '--child-frame-id', child
            ]
        )

    slam = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[
            str(config),
            {
                'use_sim_time': True,
                'odom_frame': 'my_amr/odom',
                'base_frame': 'my_amr/base_link',
                'map_frame': 'map',
                'scan_topic': '/scan',
                'mode': 'mapping'
            }
        ]
    )

    configure = TimerAction(
        period=3.0,
        actions=[
            EmitEvent(
                event=ChangeState(
                    lifecycle_node_matcher=matches_action(slam),
                    transition_id=Transition.TRANSITION_CONFIGURE
                )
            )
        ]
    )

    activate = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(slam),
                        transition_id=Transition.TRANSITION_ACTIVATE
                    )
                )
            ]
        )
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', str(rviz_config)],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    controller = Node(
        package='amr_control',
        executable='obstacle_avoidance',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(
            LaunchConfiguration('auto_move')
        )
    )

    on_active = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam,
            goal_state='active',
            entities=[
                rviz,
                TimerAction(
                    period=5.0,
                    actions=[controller]
                )
            ]
        )
    )

    def after_spawn(event, context):

        if event.returncode != 0:
            return [
                EmitEvent(
                    event=Shutdown(reason='Robot spawn failed')
                )
            ]

        actions = [
            TimerAction(
                period=8.0,
                actions=[gazebo_gui]
            ),
            bridge,
            rsp,
            jsp,
            static('base_frame_transform', 'base_link', 0, 0),
            static(
                'lidar_frame_transform',
                'my_amr/base_link/lidar_sensor',
                0.10,
                0.095
            )
        ]

        enable_slam = LaunchConfiguration(
            'enable_slam'
        ).perform(context).lower() == 'true'

        if enable_slam:

            actions.extend([slam, configure])

        else:

            actions.append(rviz)

        return actions

    return LaunchDescription([

        DeclareLaunchArgument(
            'auto_move',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'enable_slam',
            default_value='true'
        ),

        activate,
        on_active,

        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn,
                on_exit=after_spawn
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=gazebo,
                on_exit=[
                    EmitEvent(
                        event=Shutdown(
                            reason='Gazebo server exited'
                        )
                    )
                ]
            )
        ),

        gazebo,
        spawn
    ])