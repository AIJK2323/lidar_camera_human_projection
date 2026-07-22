from launch import LaunchDescription
from launch_ros.actions import Node



def generate_launch_description():

    mediapipe = Node(

        package='mediapipe_pose',

        executable='pose_node',

        name='mediapipe_pose_node',

        output='screen'

    )


    projection = Node(

        package='projection_node',

        executable='projection_node',

        name='lidar_camera_projection',

        output='screen'

    )


    return LaunchDescription([

        mediapipe,

        projection

    ])
