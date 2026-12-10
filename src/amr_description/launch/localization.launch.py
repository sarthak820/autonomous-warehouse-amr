from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    package_dir = Path(
        get_package_share_directory('amr_description')
    )

    map_file = (
        package_dir /
        'maps/autonomous_warehouse_optimized_map.yaml'
    )

    params_file = (
        package_dir /
        'config/amcl_params.yaml'
    )

    for path in (map_file, params_file):

        if not path.is_file():
            raise FileNotFoundError(path)

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'yaml_filename': str(map_file),
            'frame_id': 'map'
        }]
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[str(params_file)]
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': [
                'map_server',
                'amcl'
            ]
        }]
    )

    return LaunchDescription([
        map_server,
        amcl,
        lifecycle_manager
    ])