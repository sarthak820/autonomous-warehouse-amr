from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription

from launch.actions import (
    IncludeLaunchDescription,
    TimerAction
)

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)


def generate_launch_description():

    launch_dir = (
        Path(get_package_share_directory('amr_description')) / 'launch'
    )

    simulation = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            str(launch_dir / 'warehouse_mapping.launch.py')
        ),

        launch_arguments={
            'auto_move': 'false',
            'enable_slam': 'false'
        }.items()
    )

    localization = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            str(launch_dir / 'localization.launch.py')
        )
    )

    navigation = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            str(launch_dir / 'navigation.launch.py')
        )
    )

    return LaunchDescription([

        simulation,

        TimerAction(
            period=10.0,
            actions=[localization]
        ),

        TimerAction(
            period=20.0,
            actions=[navigation]
        )
    ])