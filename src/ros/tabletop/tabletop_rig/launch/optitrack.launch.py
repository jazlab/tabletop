"""Launch file for OptiTrack motion capture system.

Launches the OptiTrack motion capture driver with lifecycle management
and marker visualization. Configures the OptiTrack to ROS coordinate
frame transformation.

Nodes Launched:
    mocap4r2_optitrack_driver (mocap4r2_optitrack_driver): Motion capture
        driver node (lifecycle node)
    optitrack_static_transform_publisher (tf2_ros): Static TF from world
        to optitrack frame
    mocap4r2_marker_viz (mocap4r2_marker_viz): RViz visualization of
        captured markers

Config Files Loaded:
    - optitrack.yaml: OptiTrack system configuration and marker setup

Example:
    ros2 launch tabletop_rig optitrack.launch.py
"""

import math

import launch
import lifecycle_msgs.msg
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    Shutdown,
)
from launch.substitutions import (
    LaunchConfiguration,
    LaunchLogDir,
    PathJoinSubstitution,
)
from launch_ros.actions import LifecycleNode, Node, SetROSLogDir
from launch_ros.events.lifecycle import ChangeState
from launch_ros.substitutions import FindPackageShare

# Keep these defaults in sync with tabletop_py.gaze.rig_geometry. The ROS
# launch loader uses system Python; it must not import the optional gaze venv.
OPTITRACK_ORIGIN_M = (0.983, 0.623, 0.31)
WORLD_FROM_OPTITRACK_RPY = (math.pi / 2, 0.0, math.pi / 2)


def declare_arguments():
    return [
        DeclareLaunchArgument(
            "config_file",
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare("tabletop_rig"),
                    "config",
                    "optitrack.yaml",
                ]
            ),
            description="Commander config file",
        ),
        DeclareLaunchArgument(
            "log_level",
            default_value="INFO",
            description="Optitrack log level",
            choices=["DEBUG", "INFO", "WARN", "ERROR", "FATAL"],
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            choices=["true", "false"],
            description="Use simulated time",
        ),
    ]


def generate_launch_description():
    # Set ROS Log Directory
    set_ros_log_dir = SetROSLogDir(LaunchLogDir())

    # Optitrack driver
    driver = LifecycleNode(
        name="optitrack_driver",
        namespace="",
        package="mocap4r2_optitrack_driver",
        output="both",
        executable="mocap4r2_optitrack_driver_main",
        ros_arguments=["--log-level", LaunchConfiguration("log_level")],
        parameters=[
            LaunchConfiguration("config_file"),
            {
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            },
        ],
    )

    # Lifecycle state machine: configure -> activate
    # Emit configure and activate events to transition from Unconfigured
    # to Active state for the OptiTrack driver
    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=launch.events.matchers.matches_action(
                driver
            ),
            transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE,
        )
    )

    # Make the driver node take the 'activate' transition
    activate_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=launch.events.matchers.matches_action(
                driver
            ),
            transition_id=lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE,
        )
    )

    # Static transform publisher for optitrack frame
    tf_publisher = Node(
        name="optitrack_static_transform_publisher",
        package="tf2_ros",
        executable="static_transform_publisher",
        output="both",
        arguments=[
            "--x",
            str(OPTITRACK_ORIGIN_M[0]),
            "--y",
            str(OPTITRACK_ORIGIN_M[1]),
            "--z",
            str(OPTITRACK_ORIGIN_M[2]),
            "--yaw",
            str(WORLD_FROM_OPTITRACK_RPY[2]),
            "--pitch",
            str(WORLD_FROM_OPTITRACK_RPY[1]),
            "--roll",
            str(WORLD_FROM_OPTITRACK_RPY[0]),
            "--frame-id",
            "world",
            "--child-frame-id",
            "optitrack",
        ],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        ros_arguments=["--log-level", LaunchConfiguration("log_level")],
        on_exit=[Shutdown()],
    )

    # Rviz visualizer for optitrack markers
    marker_viz = Node(
        name="optitrack_marker_viz",
        package="mocap4r2_marker_viz",
        executable="mocap4r2_marker_viz",
        output="both",
        emulate_tty=True,
        parameters=[
            LaunchConfiguration("config_file"),
            {
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            },
        ],
        ros_arguments=["--log-level", LaunchConfiguration("log_level")],
        on_exit=[Shutdown()],
    )

    launch_actions = [
        *declare_arguments(),
        set_ros_log_dir,
        driver,
        configure_event,
        activate_event,
        tf_publisher,
        marker_viz,
    ]

    return LaunchDescription(launch_actions)
