from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    #pkg_name = 'wayp_plan_tools'
    #pkg_dir = get_package_share_directory(pkg_name)
    #print(pkg_dir)

    return LaunchDescription([
        Node(
            package='wayp_plan_tools',
            executable='waypoint_to_target',
            #name='wayp_to_target',
            output='screen',
            namespace='sim1',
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
        ),
        Node(
            package='sim_wayp_plan_tools',
            executable='visuals',
            output='screen',
            namespace='sim1',
            parameters=[
                {"marker_topic": "marker_steering"},
                {"mod_limit": 40}, # modulo limit for path size (publish every n-th message)
                {"path_size": 800},
                {"pose_frame": "base_link"}, 
                {"publish_steer_marker": True},
            ],
        ),
    ])
