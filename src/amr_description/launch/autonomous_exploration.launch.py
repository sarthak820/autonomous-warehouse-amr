from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    launch_dir = (
        Path(get_package_share_directory('amr_description')) / 'launch'
    )

    # Start Gazebo, SLAM, TF2 and RViz2
    simulation = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            str(launch_dir / 'warehouse_mapping.launch.py')
        ),

        launch_arguments={
            'auto_move': 'false'
        }.items()
    )

    # Start Nav2
    navigation = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            str(launch_dir / 'navigation.launch.py')
        )
    )

    # Allow simulation and SLAM to initialize
    delayed_navigation = TimerAction(

        period=15.0,

        actions=[navigation]
    )

    return LaunchDescription([

        simulation,

        delayed_navigation

    ])