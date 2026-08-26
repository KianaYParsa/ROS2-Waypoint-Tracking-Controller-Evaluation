from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    controller = LaunchConfiguration("controller").perform(context)

    controller_executables = {
        "pure_pursuit": "single_goal_pursuit",
        "single_goal_pursuit": "single_goal_pursuit",
        "stanley": "stanley_control",
        "stanley_control": "stanley_control",
        "follow_the_carrot": "follow_the_carrot",
    }
    if controller not in controller_executables:
        raise RuntimeError(
            "controller must be 'pure_pursuit', 'stanley', or "
            "'follow_the_carrot'"
        )
    controller_executable = controller_executables[controller]

    controller_parameters = [
        {"cmd_topic": "/model/vehicle_blue/cmd_vel"},
        {"wheelbase": 1.0},
        {"waypoint_topic": "targetpoints"},
        {"max_linear_velocity": 0.8},
        {"max_steering_angle": 0.5},
        {"max_angular_velocity": 1.0},
    ]

    if controller_executable == "stanley_control":
        controller_parameters.extend(
            [
                {"heading_err_gain": 1.0},
                {"cross_track_err_gain": 1.0},
                {"pursuit_gain": 0.0},
                {"speed_softening": 0.5},
            ]
        )
    package_share = FindPackageShare("sim_wayp_plan_tools")

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [package_share, "launch", "gazebo_bridge.launch.py"]
                )
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([package_share, "launch", "rviz1.launch.py"])
            ),
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
        Node(
            package="sim_wayp_plan_tools",
            executable="vehicle_marker_node",
            output="screen",
            namespace="sim1",
            parameters=[
                {"fixed_frame": "map"},
                {"vehicle_frame": "base_link"},
                {"marker_topic": "vehicle_marker"},
            ],
        ),
        Node(
            package="sim_wayp_plan_tools",
            executable="visuals",
            output="screen",
            namespace="sim1",
            parameters=[
                {"pose_frame": "base_link"},
                {"marker_topic": "marker_steering"},
                {"path_topic": "marker_path"},
            ],
        ),
        Node(
            package="wayp_plan_tools",
            executable="waypoint_loader",
            output="screen",
            namespace="sim1",
            parameters=[
                {
                    "file_dir": PathJoinSubstitution([package_share, "csv"]),
                    "file_name": LaunchConfiguration("waypoint_file"),
                }
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([package_share, "launch", "csv_saver.launch.py"])
            )
        ),
        TimerAction(
            period=4.0,
            actions=[
                Node(
                    package="wayp_plan_tools",
                    executable="waypoint_to_target",
                    output="screen",
                    namespace="sim1",
                    parameters=[
                        {"lookahead_min": 1.5},
                        {"lookahead_max": 2.5},
                        {"mps_alpha": 0.3},
                        {"mps_beta": 1.0},
                        {"max_speed": 0.8},
                        {"waypoint_topic": "waypointarray"},
                        {"tf_frame_id": "base_link"},
                        {"tf_child_frame_id": "map"},
                        {"interpolate_waypoints": True},
                    ],
                )
            ],
        ),
        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package="wayp_plan_tools",
                    executable=controller_executable,
                    output="screen",
                    namespace="sim1",
                    parameters=controller_parameters,
                )
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "controller",
                description="pure_pursuit, stanley, or follow_the_carrot",
            ),
            DeclareLaunchArgument(
                "waypoint_file",
                default_value="sim_waypoints3.csv",
            ),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            OpaqueFunction(function=launch_setup),
        ]
    )
