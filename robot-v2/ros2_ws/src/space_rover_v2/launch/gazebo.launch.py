"""
Phase 3 launch: spawn the Space Rover in Gazebo Ionic (gz-sim 8) via ros_gz_sim,
start robot_state_publisher from the xacro, and bridge Gazebo topics to ROS 2.
"""

import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription, DeclareLaunchArgument,
    SetEnvironmentVariable, AppendEnvironmentVariable, TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    pkg_share = get_package_share_directory('space_rover_v2')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(pkg_share, 'urdf', 'rover.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    worlds_dir = os.path.join(pkg_share, 'worlds')
    world_name = 'mars_world.sdf'
    bridge_config = os.path.join(pkg_share, 'config', 'bridge.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use simulation (Gazebo) clock'
    )

    # Intel Iris Xe in VMware needs software GL (matches system_environment.md)
    set_libgl = SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1')

    # The install path contains a space ("MAR Project"), which breaks gz sim
    # argument parsing — it tries to fetch the path from Fuel. Put the worlds
    # dir on the resource path so we can reference the world by basename.
    set_gz_res = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', worlds_dir)

    # ── Gazebo Ionic via ros_gz_sim ──────────────────────────────────
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            # -s = server only (no GUI process) — avoids snap libpthread crash
            # on Ubuntu systems where snap core20 is installed.
            # To also open the Gazebo GUI, run in a separate terminal:
            #   gz sim -g
            'gz_args': f'-s -r -v 3 {world_name}',
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # ── robot_state_publisher ────────────────────────────────────────
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }],
    )

    # ── Spawn rover in Gazebo (ros_gz_sim create) ────────────────────
    # Delayed 3 s so the gz server has loaded the world before we try to
    # spawn.  z=0.3 gives the robot enough clearance to land cleanly;
    # spawning flush with the ground (z=0.1) causes the physics engine to
    # push the model underground on the first step.
    spawn_rover = TimerAction(
        period=3.0,
        actions=[Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_space_rover_v2',
            output='screen',
            arguments=[
                '-name',  'space_rover_v2',
                '-topic', 'robot_description',
                '-x', '0.0',
                '-y', '0.0',
                '-z', '0.3',
            ],
        )],
    )

    # ── ros_gz_bridge: Gazebo Transport ⇄ ROS 2 ──────────────────────
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_config,
            'use_sim_time': use_sim_time,
        }],
    )

    # ── Relay odom TF — DiffDrive publishes /tf via the bridge, so
    #    this is only needed if you prefer RSP-only TF. Kept off by default.

    return LaunchDescription([
        set_libgl,
        set_gz_res,
        declare_use_sim_time,
        gz_sim,
        rsp,
        spawn_rover,
        bridge,
    ])
