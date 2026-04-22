"""
Phase 7 launch: Bug-2 autonomous navigation + live SLAM mapping.

Includes slam.launch.py verbatim (the identical pipeline used for manual
drive mapping) and layers the Bug-2 navigator node on top of it.
This guarantees SLAM works exactly as it does when driving manually.

Usage:
    ros2 launch space_rover_v2 bug2_slam.launch.py
    ros2 launch space_rover_v2 bug2_slam.launch.py goal_x:=4.0 goal_y:=3.5

Launch arguments:
    goal_x      Target X in metres from spawn  (default 5.0, world limit ±6 m)
    goal_y      Target Y in metres from spawn  (default 5.0, world limit ±6 m)
    use_sim_time  true (default)
    use_rviz      false (default) — set true to open RViz

Timing:
    0 s   Gazebo + bridge + RSP (slam.launch.py handles this)
    3 s   Robot spawns (internal delay in gazebo.launch.py)
    10 s  slam_toolbox configure + activate
    15 s  auto_map_saver starts
    20 s  Bug-2 navigator starts (Gazebo + SLAM reliably up by then)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg_share = get_package_share_directory('space_rover_v2')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz     = LaunchConfiguration('use_rviz')
    goal_x       = LaunchConfiguration('goal_x')
    goal_y       = LaunchConfiguration('goal_y')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use Gazebo simulation clock'
    )
    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='false',
        description='Launch RViz2 alongside the simulation'
    )
    declare_goal_x = DeclareLaunchArgument(
        'goal_x', default_value='-3.5',
        description='Goal X in metres from spawn (world limit: -6 to +6)'
    )
    declare_goal_y = DeclareLaunchArgument(
        'goal_y', default_value='4.0',
        description='Goal Y in metres from spawn (world limit: -6 to +6)'
    )

    # ── Include the full working SLAM pipeline (same as Feature 1) ────────
    # slam.launch.py starts: Gazebo + odom_to_tf + slam_toolbox (LifecycleNode)
    # + auto_map_saver.  This is identical to the manual-drive mapping setup.
    slam_pipeline = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'slam.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_rviz':     use_rviz,
        }.items(),
    )

    # ── Bug-2 navigator ───────────────────────────────────────────────────
    # Delayed 20 s: slam.launch.py's internal 10 s slam delay + extra margin
    # so /odom and /scan are publishing reliably before Bug-2 starts.
    bug2 = TimerAction(
        period=20.0,
        actions=[Node(
            package='space_rover_v2',
            executable='bug2_navigator.py',
            name='bug2_navigator',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'goal_x':       goal_x,
                'goal_y':       goal_y,
            }],
        )],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_use_rviz,
        declare_goal_x,
        declare_goal_y,
        slam_pipeline,
        bug2,
    ])
