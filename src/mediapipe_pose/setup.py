from setuptools import find_packages, setup

package_name = 'mediapipe_pose'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml'],
        ),
        (
            'share/' + package_name + '/launch',
            ['launch/mediapipe_pose.launch.py'],
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ayan Islam',
    maintainer_email='ayanislamedu004@gmail.com',
    description='ROS 2 package for real-time human pose estimation using MediaPipe Pose and Intel RealSense D455 RGB images.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pose_node = mediapipe_pose.pose_node:main',
        ],
    },
)
