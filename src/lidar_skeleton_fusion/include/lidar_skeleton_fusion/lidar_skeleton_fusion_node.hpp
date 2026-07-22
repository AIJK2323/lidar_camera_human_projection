#ifndef LIDAR_SKELETON_FUSION__LIDAR_SKELETON_FUSION_NODE_HPP_
#define LIDAR_SKELETON_FUSION__LIDAR_SKELETON_FUSION_NODE_HPP_

#include <array>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace lidar_skeleton_fusion
{

/// Number of body landmarks MediaPipe Pose publishes per frame.
constexpr int kNumLandmarks = 33;

/// A single 2D MediaPipe landmark: pixel coordinates + detection confidence.
struct Landmark2D
{
  float u{0.0F};
  float v{0.0F};
  float confidence{0.0F};
};

/// Best 3D candidate LiDAR point found so far for a given joint.
struct JointCandidate
{
  bool valid{false};
  bool interpolated{false};  ///< true if this point was back-filled, not a real LiDAR return
  float pixel_dist_sq{std::numeric_limits<float>::max()};
  Eigen::Vector3f point_lidar_frame{Eigen::Vector3f::Zero()};
};

/// Cached pinhole camera intrinsics.
struct CameraIntrinsics
{
  bool valid{false};
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};
  int width{0};
  int height{0};
};

/// Node that fuses a Seyond Robin W LiDAR point cloud with a 2D MediaPipe
/// pose skeleton (derived from an Intel RealSense D455 RGB image) to
/// publish a sparse 3D human skeleton as a PointCloud2.
class LidarSkeletonFusionNode : public rclcpp::Node
{
public:
  explicit LidarSkeletonFusionNode(const rclcpp::NodeOptions & options);

private:
  // --- Callbacks -----------------------------------------------------
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
  void poseLandmarksCallback(const std_msgs::msg::Float32MultiArray::ConstSharedPtr msg);
  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  // --- Helpers ---------------------------------------------------------
  std::optional<Eigen::Isometry3f> lookupLidarToCameraTransform(const rclcpp::Time & stamp);
  static bool project(
    const Eigen::Vector3f & point_cam_frame, const CameraIntrinsics & intrinsics,
    float & u, float & v);
  static Eigen::Vector3f unproject(
    float u, float v, float depth, const CameraIntrinsics & intrinsics);
  void fillMissingJoints(
    std::array<JointCandidate, kNumLandmarks> & candidates,
    const std::array<Landmark2D, kNumLandmarks> & landmarks,
    const std::array<bool, kNumLandmarks> & joint_active,
    const CameraIntrinsics & intrinsics, const Eigen::Isometry3f & lidar_to_cam);
  void appendBoneInterpolationPoints(
    const std::array<JointCandidate, kNumLandmarks> & candidates,
    std::vector<Eigen::Vector4f> & out_points) const;
  void publishSkeletonCloud(
    const std::vector<Eigen::Vector4f> & points,
    const std_msgs::msg::Header & header);

  // --- Parameters --------------------------------------------------
  std::string lidar_frame_;
  std::string camera_frame_;
  double pixel_radius_{15.0};
  double min_landmark_confidence_{0.5};
  double min_range_{0.1};
  double max_range_{15.0};
  double tf_timeout_sec_{0.05};
  bool fill_missing_joints_{true};
  bool interpolate_bones_{true};
  int bone_points_per_segment_{6};

  // --- State -------------------------------------------------------
  CameraIntrinsics intrinsics_;
  std::mutex intrinsics_mutex_;

  std::array<Landmark2D, kNumLandmarks> latest_landmarks_{};
  bool has_landmarks_{false};
  rclcpp::Time landmarks_stamp_;
  std::mutex landmarks_mutex_;

  // --- ROS interfaces ------------------------------------------------
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr skeleton_pub_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace lidar_skeleton_fusion

#endif  // LIDAR_SKELETON_FUSION__LIDAR_SKELETON_FUSION_NODE_HPP_
