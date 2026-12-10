from setuptools import find_packages, setup

package_name = 'amr_control'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        ('share/' + package_name, ['package.xml']),
    ],

    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='Sarthak Patil',
    maintainer_email='sarthak@todo.todo',

    description=(
        'Autonomous warehouse mobile robot control, '
        'frontier exploration, custom A* path planning, '
        'navigation and warehouse task management.'
    ),

    license='Apache-2.0',

    extras_require={
        'test': ['pytest'],
    },

    entry_points={
        'console_scripts': [
            'obstacle_avoidance = amr_control.obstacle_avoidance:main',
            'frontier_explorer = amr_control.frontier_explorer:main',
            'performance_monitor = amr_control.performance_monitor:main',
            'waypoint_navigator = amr_control.waypoint_navigator:main',
            'custom_astar_planner = amr_control.custom_astar_planner:main',
            'custom_path_follower = amr_control.custom_path_follower:main',
            'warehouse_task_manager = amr_control.warehouse_task_manager:main',
        ],
    },
)