"""
Phase 5 launch: bring up Gazebo + robot + slam_toolbox (online async, mapping mode)
+ auto_map_saver (saves ~/mars_map_auto every 10 s) + optional RViz.

Drive the rover around to explore. The map is saved automatically every 10 s.
To force a save immediately:
    ros2 service call /auto_map_saver/save_now std_srvs/srv/Trigger {}

Or save manually:
    ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
        "{name: {data: '$HOME/mars_map'}}"

Then use the saved map with navigation.launch.py (Phase 6).
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription, DeclareLaunchArgument,
    TimerAction, EmitEvent, RegisterEventHandler, LogInfo,
)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, AndSubstitution, NotSubstitution
from launch_ros.actions import Node, LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():

    pkg_share = get_package_share_directory('space_rover_v2')

    slam_params = os.path.join(pkg_share, 'config', 'slam_params.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'slam.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz     = LaunchConfiguration('use_rviz')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use simulation (Gazebo) clock'
    )
    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='false',
        description='Launch RViz2 (disable if snap libpthread crash occurs)'
    )

    # ── Gazebo + rover + bridge ──────────────────────────────────────────
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    # ── odom → base_footprint TF ─────────────────────────────────────────
    # Derives the TF from /odom instead of the Gazebo bridge's /tf topic.
    # The DiffDrive plugin publishes TF on a model-scoped gz topic that the
    # bridge doesn't map; this node is the single authoritative TF source.
    odom_tf = Node(
        package='space_rover_v2',
        executable='odom_to_tf.py',
        name='odom_to_tf',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # ── slam_toolbox — LifecycleNode, matching official online_async_launch ──
    # async_slam_toolbox_node is a lifecycle node: it must be explicitly
    # configured then activated before it processes any scans.  Using a plain
    # Node() skips those transitions and slam_toolbox sits idle forever.
    # Delayed 10 s so Gazebo, bridge, /clock, and odom_to_tf are all
    # publishing before slam_toolbox tries to look up TF for the first scan.
    slam_node = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[
            slam_params,
            {
                'use_sim_time': use_sim_time,
                'use_lifecycle_manager': False,
            },
        ],
    )

    # configure → activate automatically (autostart=true, no lifecycle manager)
    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(slam_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )

    activate_event = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                LogInfo(msg='[slam_toolbox] configured — activating now'),
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(slam_node),
                    transition_id=Transition.TRANSITION_ACTIVATE,
                )),
            ],
        )
    )

    slam = TimerAction(
        period=10.0,
        actions=[slam_node, configure_event, activate_event],
    )

    # ── RViz (optional) ─────────────────────────────────────────────────
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
    )

    # ── auto_map_saver — saves ~/mars_map_auto every 10 s ────────────────
    # Delayed 15 s to give slam_toolbox time to fully activate first.
    auto_saver = TimerAction(
        period=15.0,
        actions=[Node(
            package='space_rover_v2',
            executable='auto_map_saver.py',
            name='auto_map_saver',
            output='screen',
            parameters=[{
                'save_interval': 10,
                'map_path': os.path.expanduser('~/mars_map_auto'),
            }],
        )],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_use_rviz,
        gazebo,
        odom_tf,
        slam,
        auto_saver,
        rviz,
    ])
