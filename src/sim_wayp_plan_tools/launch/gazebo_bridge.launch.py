from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    return LaunchDescription([
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            #name='ros_gz_bridge_1',
            arguments=[
                '/model/vehicle_blue/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                '/model/vehicle_blue/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',  
            ],
            output='screen',
        ),
        Node(
            package='sim_wayp_plan_tools',
            executable='pose_arr_to_tf',
            #name='pose_arr_to_tf1',
            output='screen',
            parameters=[
                {"odometry_topic": "/model/vehicle_blue/odometry"},
                {"parent_frame": "map"},
                {"child_frame": "base_link"},
                {"initial_x": 0.0},
                {"initial_y": 2.0},
                {"initial_z": 0.0},
                {"initial_yaw": 0.0},
            ],
        )
        

    ])
