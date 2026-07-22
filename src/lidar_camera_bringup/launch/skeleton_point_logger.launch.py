from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    mediapipe = Node(
        package='mediapipe_pose',
        executable='pose_node',
        name='mediapipe_pose_node',
        output='screen'
    )

    logger = Node(
        package='lidar_camera_human_projection',
        executable='pointcloud_logger',
        name='pointcloud_logger',
        output='screen'
    )

    pixel_radius_arg = DeclareLaunchArgument(
        "pixel_radius",
        default_value="15.0",
        description="Pixel radius around each 2D joint used to match LiDAR points."
    )

    min_confidence_arg = DeclareLaunchArgument(
        "min_landmark_confidence",
        default_value="0.5",
        description="Minimum MediaPipe landmark confidence to consider a joint."
    )

    lidar_frame_arg = DeclareLaunchArgument(
        "lidar_frame",
        default_value="seyond"
    )

    camera_frame_arg = DeclareLaunchArgument(
        "camera_frame",
        default_value="camera_color_optical_frame"
    )

    fill_missing_arg = DeclareLaunchArgument(
        "fill_missing_joints",
        default_value="true",
        description="Back-fill joints with no direct LiDAR return using neighbor depth."
    )

    interpolate_bones_arg = DeclareLaunchArgument(
        "interpolate_bones",
        default_value="true",
        description="Add interpolated points along each skeleton bone segment."
    )

    bone_points_arg = DeclareLaunchArgument(
        "bone_points_per_segment",
        default_value="6",
        description="Number of interpolated points per bone segment."
    )

    node = Node(
        package="lidar_skeleton_fusion",
        executable="lidar_skeleton_fusion_node",
        name="lidar_skeleton_fusion_node",
        output="screen",
        parameters=[{
            "pixel_radius": LaunchConfiguration("pixel_radius"),
            "min_landmark_confidence": LaunchConfiguration("min_landmark_confidence"),
            "lidar_frame": LaunchConfiguration("lidar_frame"),
            "camera_frame": LaunchConfiguration("camera_frame"),
            "fill_missing_joints": LaunchConfiguration("fill_missing_joints"),
            "interpolate_bones": LaunchConfiguration("interpolate_bones"),
            "bone_points_per_segment": LaunchConfiguration("bone_points_per_segment"),
            "camera_info_topic": "/camera/camera/color/camera_info",
            "lidar_topic": "/iv_points",
            "pose_topic": "/pose_landmarks_2d",
            "output_topic": "/skeleton_3d",
        }],
    )

    return LaunchDescription([

        mediapipe,
        

        pixel_radius_arg,
        min_confidence_arg,
        lidar_frame_arg,
        camera_frame_arg,
        fill_missing_arg,
        interpolate_bones_arg,
        bone_points_arg,

        node,

    ])
