#!/usr/bin/env python3

# ROS2 Python Client Library

import rclpy
from rclpy.node import Node

# ROS2 message types
# Image: used for camera images and mask/overlay images
# Float32MultiArray: used to publish the 2D pose landmark coordinates
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

# Converts between ROS Image messages and OpenCV images
from cv_bridge import CvBridge

# Computer vision libraries
import cv2
import mediapipe as mp # MediaPipe human pose estimation framework
import numpy as np


class MediaPipePoseNode(Node):

    def __init__(self):
         # Initialize ROS2 node with name "mediapipe_pose_node"
        super().__init__('mediapipe_pose_node')

        self.bridge = CvBridge()

        # Pose landmarks publisher
        # CvBridge allows conversion between ROS Image messages
        # and OpenCV image arrays for processing
        # Publishes 33 MediaPipe body landmarks.
        # Each landmark contains:
        # x pixel coordinate
        # y pixel coordinate
        # visibility/confidence value
        #
        # Message format:
        # [x1,y1,confidence1,x2,y2,confidence2,...]
        #
        # This topic can be used later for:
        # - human tracking
        # - LiDAR-camera association
        # - skeleton visualization
        
        self.pose_pub = self.create_publisher(
            Float32MultiArray,
            '/pose_landmarks_2d',
            10
        )

        # Skeleton overlay image
        # Publishes the RGB image with the detected skeleton drawn on it.
        # Useful for visualization and debugging in RViz.
        
        self.image_pub = self.create_publisher(
            Image,
            '/pose_overlay',
            10
        )

        # Person segmentation mask
        # Publishes a binary segmentation mask.
        #
        # Pixel value:
        # 255 -> belongs to detected person
        # 0   -> background
        #
        # This mask can be used to filter LiDAR points
        # that project onto the human body.
        
        self.mask_pub = self.create_publisher(
            Image,
            '/person_mask',
            10
        )

        # RGB image subscription
        self.subscription = self.create_subscription(
            Image,
            '/camera/camera/color/image_raw', # Change to your own topic
            self.image_callback,
            10
        )

         # Load MediaPipe Pose module
         
        self.mp_pose = mp.solutions.pose
        
        # Initialize pose estimation model
        self.pose = self.mp_pose.Pose(
            # False means the model tracks movement between frames
            # instead of treating every image as independent
            static_image_mode=False,
            
            # Model complexity:
            # 0 = fastest, least accurate
            # 1 = balanced
            # 2 = slowest, highest accuracy
            model_complexity=1,
            
            # Applies temporal filtering to reduce landmark jitter
            smooth_landmarks=True,
            
            # Enables person segmentation output
            enable_segmentation=True,
            
            # Smooths the segmentation mask between frames
            smooth_segmentation=True,
            
            # Minimum confidence required before accepting detection
            min_detection_confidence=0.5,
            
            # Minimum confidence required for tracking
            min_tracking_confidence=0.5
        )

        self.connections = self.mp_pose.POSE_CONNECTIONS

        self.get_logger().info("MediaPipe Pose + Segmentation Node Started")

    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(
            msg,
            desired_encoding='bgr8'
        )

        rgb = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2RGB
        )

        results = self.pose.process(rgb)

        ####################################################
        # Publish segmentation mask
        ####################################################
        if results.segmentation_mask is not None:

            mask = (results.segmentation_mask > 0.5).astype(np.uint8) * 255

            mask_msg = self.bridge.cv2_to_imgmsg(
                mask,
                encoding="mono8"
            )

            mask_msg.header = msg.header

            self.mask_pub.publish(mask_msg)

        ####################################################
        # Publish pose landmarks
        ####################################################
        landmarks_msg = Float32MultiArray()

        if results.pose_landmarks:

            h, w, _ = frame.shape

            points = []

            for lm in results.pose_landmarks.landmark:

                x = lm.x * w
                y = lm.y * h
                visibility = lm.visibility

                points.extend([
                    x,
                    y,
                    visibility
                ])

            landmarks_msg.data = points

            self.pose_pub.publish(landmarks_msg)

            ####################################################
            # Draw skeleton
            ####################################################

            for connection in self.connections:

                a, b = connection

                p1 = results.pose_landmarks.landmark[a]
                p2 = results.pose_landmarks.landmark[b]

                x1 = int(p1.x * w)
                y1 = int(p1.y * h)

                x2 = int(p2.x * w)
                y2 = int(p2.y * h)

                cv2.line(
                    frame,
                    (x1, y1),
                    (x2, y2),
                    (0, 255, 0),
                    2
                )

            ####################################################
            # Draw joints
            ####################################################

            for lm in results.pose_landmarks.landmark:

                x = int(lm.x * w)
                y = int(lm.y * h)

                cv2.circle(
                    frame,
                    (x, y),
                    4,
                    (0, 0, 255),
                    -1
                )

        ####################################################
        # Publish overlay image
        ####################################################

        out = self.bridge.cv2_to_imgmsg(
            frame,
            encoding="bgr8"
        )

        out.header = msg.header

        self.image_pub.publish(out)


def main(args=None):

    rclpy.init(args=args)

    node = MediaPipePoseNode()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
