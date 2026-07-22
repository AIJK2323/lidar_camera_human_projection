#include "lidar_skeleton_fusion/lidar_skeleton_fusion_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/exceptions.h>
#include <tf2_eigen/tf2_eigen.hpp>

namespace lidar_skeleton_fusion
{

namespace
{
/// Standard MediaPipe Pose skeletal connections (landmark index pairs).
/// Used to (a) back-fill a joint that has no direct LiDAR return by
/// borrowing depth from a connected neighbor, and (b) draw continuous
/// "bone" point-lines between joints so the published cloud reads as a
/// full connected skeleton rather than isolated dots.
constexpr std::array<std::pair<int, int>, 35> kPoseConnections{{
    {0, 1}, {1, 2}, {2, 3}, {3, 7}, {0, 4}, {4, 5}, {5, 6}, {6, 8}, {9, 10},
    {11, 12}, {11, 13}, {13, 15}, {15, 17}, {15, 19}, {15, 21}, {17, 19},
    {12, 14}, {14, 16}, {16, 18}, {16, 20}, {16, 22}, {18, 20},
    {11, 23}, {12, 24}, {23, 24}, {23, 25}, {25, 27}, {27, 29}, {27, 31}, {29, 31},
    {24, 26}, {26, 28}, {28, 30}, {28, 32}, {30, 32}
  }};
}  // namespace

using std::placeholders::_1;

LidarSkeletonFusionNode::LidarSkeletonFusionNode(const rclcpp::NodeOptions & options)
: Node("lidar_skeleton_fusion_node", options)
{
  // ---- Parameters -----------------------------------------------------
  lidar_frame_ = declare_parameter<std::string>("lidar_frame", "seyond");
  camera_frame_ = declare_parameter<std::string>("camera_frame", "camera_color_optical_frame");
  pixel_radius_ = declare_parameter<double>("pixel_radius", 15.0);
  min_landmark_confidence_ = declare_parameter<double>("min_landmark_confidence", 0.5);
  min_range_ = declare_parameter<double>("min_range", 0.1);
  max_range_ = declare_parameter<double>("max_range", 15.0);
  tf_timeout_sec_ = declare_parameter<double>("tf_timeout_sec", 0.05);
  fill_missing_joints_ = declare_parameter<bool>("fill_missing_joints", true);
  interpolate_bones_ = declare_parameter<bool>("interpolate_bones", true);
  bone_points_per_segment_ = declare_parameter<int>("bone_points_per_segment", 6);

  const std::string camera_info_topic =
    declare_parameter<std::string>("camera_info_topic", "/camera/camera/color/camera_info");
  const std::string lidar_topic = declare_parameter<std::string>("lidar_topic", "/iv_points");
  const std::string pose_topic =
    declare_parameter<std::string>("pose_topic", "/pose_landmarks_2d");
  const std::string output_topic = declare_parameter<std::string>("output_topic", "/3d_skeleton");

  // ---- TF -------------------------------------------------------------
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // ---- QoS --------------------------------------------------------------
  // Sensor data: best-effort, small queue, drop old messages -> keeps
  // the pipeline running in real time even under load.
  const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);

  // ---- Publishers / subscribers -----------------------------------
  skeleton_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, rclcpp::QoS(10));

  camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    camera_info_topic, rclcpp::QoS(10),
    std::bind(&LidarSkeletonFusionNode::cameraInfoCallback, this, _1));

  pose_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
    pose_topic, sensor_qos, std::bind(&LidarSkeletonFusionNode::poseLandmarksCallback, this, _1));

  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    lidar_topic, sensor_qos, std::bind(&LidarSkeletonFusionNode::pointCloudCallback, this, _1));

  RCLCPP_INFO(
    get_logger(),
    "lidar_skeleton_fusion_node started\n"
    "  lidar_frame:   %s\n"
    "  camera_frame:  %s\n"
    "  camera_info:   %s\n"
    "  lidar_topic:   %s\n"
    "  pose_topic:    %s\n"
    "  output_topic:  %s\n"
    "  pixel_radius:  %.2f px\n"
    "  min_conf:      %.2f\n"
    "  fill_missing:  %s\n"
    "  bone_lines:    %s",
    lidar_frame_.c_str(), camera_frame_.c_str(), camera_info_topic.c_str(), lidar_topic.c_str(),
    pose_topic.c_str(), output_topic.c_str(), pixel_radius_, min_landmark_confidence_,
    fill_missing_joints_ ? "true" : "false", interpolate_bones_ ? "true" : "false");
}

// ---------------------------------------------------------------------
void LidarSkeletonFusionNode::cameraInfoCallback(
  const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(intrinsics_mutex_);
  // K = [fx 0 cx; 0 fy cy; 0 0 1] (row-major, 9 elements).
  intrinsics_.fx = msg->k[0];
  intrinsics_.fy = msg->k[4];
  intrinsics_.cx = msg->k[2];
  intrinsics_.cy = msg->k[5];
  intrinsics_.width = static_cast<int>(msg->width);
  intrinsics_.height = static_cast<int>(msg->height);
  intrinsics_.valid = intrinsics_.fx > 0.0 && intrinsics_.fy > 0.0;
}

// ---------------------------------------------------------------------
void LidarSkeletonFusionNode::poseLandmarksCallback(
  const std_msgs::msg::Float32MultiArray::ConstSharedPtr msg)
{
  if (msg->data.size() < static_cast<size_t>(kNumLandmarks) * 3) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Received /pose_landmarks_2d with %zu floats, expected at least %d. Ignoring frame.",
      msg->data.size(), kNumLandmarks * 3);
    return;
  }

  std::lock_guard<std::mutex> lock(landmarks_mutex_);
  for (int i = 0; i < kNumLandmarks; ++i) {
    const size_t base = static_cast<size_t>(i) * 3;
    latest_landmarks_[i].u = msg->data[base + 0];
    latest_landmarks_[i].v = msg->data[base + 1];
    latest_landmarks_[i].confidence = msg->data[base + 2];
  }
  has_landmarks_ = true;
  landmarks_stamp_ = this->now();
}

// ---------------------------------------------------------------------
std::optional<Eigen::Isometry3f> LidarSkeletonFusionNode::lookupLidarToCameraTransform(
  const rclcpp::Time & stamp)
{
  geometry_msgs::msg::TransformStamped tf_msg;
  try {
    // Prefer the transform at the cloud's timestamp; fall back to the
    // latest available transform if extrapolation would be required.
    tf_msg = tf_buffer_->lookupTransform(
      camera_frame_, lidar_frame_, stamp,
      rclcpp::Duration::from_seconds(tf_timeout_sec_));
  } catch (const tf2::TransformException & ex) {
    try {
      tf_msg = tf_buffer_->lookupTransform(camera_frame_, lidar_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex2) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "TF lookup %s -> %s failed: %s", lidar_frame_.c_str(),
        camera_frame_.c_str(), ex2.what());
      return std::nullopt;
    }
  }

  const Eigen::Isometry3d transform_d = tf2::transformToEigen(tf_msg.transform);
  return transform_d.cast<float>();
}

// ---------------------------------------------------------------------
bool LidarSkeletonFusionNode::project(
  const Eigen::Vector3f & point_cam_frame, const CameraIntrinsics & intrinsics, float & u,
  float & v)
{
  // Points behind or exactly at the camera plane cannot be projected.
  if (point_cam_frame.z() <= 1e-4F) {
    return false;
  }
  u = static_cast<float>(intrinsics.fx) * (point_cam_frame.x() / point_cam_frame.z()) +
    static_cast<float>(intrinsics.cx);
  v = static_cast<float>(intrinsics.fy) * (point_cam_frame.y() / point_cam_frame.z()) +
    static_cast<float>(intrinsics.cy);
  return true;
}

// ---------------------------------------------------------------------
Eigen::Vector3f LidarSkeletonFusionNode::unproject(
  float u, float v, float depth, const CameraIntrinsics & intrinsics)
{
  // Inverse pinhole model: given a pixel and an assumed depth (camera Z),
  // recover the 3D point in the camera optical frame.
  const float x = (u - static_cast<float>(intrinsics.cx)) * depth / static_cast<float>(intrinsics.fx);
  const float y = (v - static_cast<float>(intrinsics.cy)) * depth / static_cast<float>(intrinsics.fy);
  return Eigen::Vector3f(x, y, depth);
}

// ---------------------------------------------------------------------
void LidarSkeletonFusionNode::pointCloudCallback(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  // ---- Guard: need intrinsics ---------------------------------------
  CameraIntrinsics intrinsics;
  {
    std::lock_guard<std::mutex> lock(intrinsics_mutex_);
    intrinsics = intrinsics_;
  }
  if (!intrinsics.valid) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "No valid camera intrinsics received yet on camera_info topic; skipping frame.");
    return;
  }

  // ---- Guard: need a recent skeleton ---------------------------------
  std::array<Landmark2D, kNumLandmarks> landmarks{};
  {
    std::lock_guard<std::mutex> lock(landmarks_mutex_);
    if (!has_landmarks_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "No /pose_landmarks_2d received yet; skipping frame.");
      return;
    }
    landmarks = latest_landmarks_;
  }

  // ---- Guard: need TF --------------------------------------------------
  const auto lidar_to_cam_opt = lookupLidarToCameraTransform(msg->header.stamp);
  if (!lidar_to_cam_opt.has_value()) {
    return;
  }
  const Eigen::Isometry3f & lidar_to_cam = lidar_to_cam_opt.value();

  // ---- Locate x/y/z fields in the incoming cloud -----------------------
  bool has_xyz = false;
  for (const auto & field : msg->fields) {
    if (field.name == "x") {has_xyz = true;}
  }
  if (!has_xyz || msg->height * msg->width == 0) {
    return;
  }

  sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");

  const float radius_px = static_cast<float>(pixel_radius_);
  const float radius_sq = radius_px * radius_px;
  const float min_range_sq = static_cast<float>(min_range_ * min_range_);
  const float max_range_sq = static_cast<float>(max_range_ * max_range_);

  // Pre-filter which joints are usable this frame (confidence gate) so the
  // inner loop over points only tests active joints.
  std::array<bool, kNumLandmarks> joint_active{};
  int num_active_joints = 0;
  for (int j = 0; j < kNumLandmarks; ++j) {
    joint_active[j] = landmarks[j].confidence >= static_cast<float>(min_landmark_confidence_);
    if (joint_active[j]) {++num_active_joints;}
  }
  if (num_active_joints == 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "All 2D landmarks are below min_landmark_confidence (%.2f); skipping frame.",
      min_landmark_confidence_);
    return;
  }

  std::array<JointCandidate, kNumLandmarks> best_candidates{};

  // ---- Main fusion loop: O(N_points * N_active_joints), trivial cost
  // for a few tens of thousands of LiDAR points against <=33 joints. -----
  for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
    const float x = *it_x;
    const float y = *it_y;
    const float z = *it_z;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;
    }

    const Eigen::Vector3f p_lidar(x, y, z);
    const float range_sq = p_lidar.squaredNorm();
    if (range_sq < min_range_sq || range_sq > max_range_sq) {
      continue;
    }

    const Eigen::Vector3f p_cam = lidar_to_cam * p_lidar;

    float u = 0.0F;
    float v = 0.0F;
    if (!project(p_cam, intrinsics, u, v)) {
      continue;
    }
    if (u < 0.0F || v < 0.0F || u >= static_cast<float>(intrinsics.width) ||
      v >= static_cast<float>(intrinsics.height))
    {
      continue;
    }

    for (int j = 0; j < kNumLandmarks; ++j) {
      if (!joint_active[j]) {continue;}
      const float du = u - landmarks[j].u;
      const float dv = v - landmarks[j].v;
      const float dist_sq = du * du + dv * dv;
      if (dist_sq > radius_sq) {continue;}

      // Keep the closest (in pixel space) LiDAR point for each joint —
      // this yields one clean 3D point per joint rather than a noisy
      // cluster, which is what we want for a skeleton visualization.
      if (dist_sq < best_candidates[j].pixel_dist_sq) {
        best_candidates[j].valid = true;
        best_candidates[j].pixel_dist_sq = dist_sq;
        best_candidates[j].point_lidar_frame = p_lidar;
      }
    }
  }

  if (fill_missing_joints_) {
    fillMissingJoints(best_candidates, landmarks, joint_active, intrinsics, lidar_to_cam);
  }

  std::vector<Eigen::Vector4f> output_points;
  output_points.reserve(kNumLandmarks + 64);
  for (int j = 0; j < kNumLandmarks; ++j) {
    if (!best_candidates[j].valid) {continue;}
    const auto & p = best_candidates[j].point_lidar_frame;
    // Real LiDAR hits keep their joint id; back-filled joints are tagged
    // with id + 100 so RViz coloring can tell them apart if desired.
    const float id = static_cast<float>(j) + (best_candidates[j].interpolated ? 100.0F : 0.0F);
    output_points.emplace_back(p.x(), p.y(), p.z(), id);
  }

  if (interpolate_bones_) {
    appendBoneInterpolationPoints(best_candidates, output_points);
  }

  publishSkeletonCloud(output_points, msg->header);
}

// ---------------------------------------------------------------------
void LidarSkeletonFusionNode::fillMissingJoints(
  std::array<JointCandidate, kNumLandmarks> & candidates,
  const std::array<Landmark2D, kNumLandmarks> & landmarks,
  const std::array<bool, kNumLandmarks> & joint_active,
  const CameraIntrinsics & intrinsics, const Eigen::Isometry3f & lidar_to_cam)
{
  // Build an adjacency list from the bone table once; cheap at 35 edges.
  std::array<std::vector<int>, kNumLandmarks> neighbors{};
  for (const auto & edge : kPoseConnections) {
    neighbors[edge.first].push_back(edge.second);
    neighbors[edge.second].push_back(edge.first);
  }

  const Eigen::Isometry3f cam_to_lidar = lidar_to_cam.inverse();

  // Global fallback depth: average camera-frame Z of every real hit,
  // used only if a missing joint has no valid neighbor to borrow from.
  float sum_depth = 0.0F;
  int num_depth_samples = 0;
  for (int j = 0; j < kNumLandmarks; ++j) {
    if (!candidates[j].valid) {continue;}
    const Eigen::Vector3f p_cam = lidar_to_cam * candidates[j].point_lidar_frame;
    sum_depth += p_cam.z();
    ++num_depth_samples;
  }
  if (num_depth_samples == 0) {
    return;  // nothing to borrow depth from at all this frame
  }
  const float fallback_depth = sum_depth / static_cast<float>(num_depth_samples);

  // Iterate a few times so depth can propagate outward from real hits
  // through chains of missing joints (e.g. wrist -> elbow -> shoulder).
  for (int pass = 0; pass < 3; ++pass) {
    bool changed = false;
    for (int j = 0; j < kNumLandmarks; ++j) {
      if (!joint_active[j] || candidates[j].valid) {continue;}

      float sum_neighbor_depth = 0.0F;
      int num_neighbors = 0;
      for (int n : neighbors[j]) {
        if (!candidates[n].valid) {continue;}
        const Eigen::Vector3f p_cam = lidar_to_cam * candidates[n].point_lidar_frame;
        sum_neighbor_depth += p_cam.z();
        ++num_neighbors;
      }

      const float depth = num_neighbors > 0 ?
        sum_neighbor_depth / static_cast<float>(num_neighbors) : fallback_depth;
      if (num_neighbors == 0 && pass < 2) {
        // Give real/adjacent-filled neighbors a chance to fill in first.
        continue;
      }

      const Eigen::Vector3f p_cam = unproject(landmarks[j].u, landmarks[j].v, depth, intrinsics);
      candidates[j].valid = true;
      candidates[j].interpolated = true;
      candidates[j].point_lidar_frame = cam_to_lidar * p_cam;
      changed = true;
    }
    if (!changed) {break;}
  }
}

// ---------------------------------------------------------------------
void LidarSkeletonFusionNode::appendBoneInterpolationPoints(
  const std::array<JointCandidate, kNumLandmarks> & candidates,
  std::vector<Eigen::Vector4f> & out_points) const
{
  const int steps = std::max(1, bone_points_per_segment_);
  for (const auto & edge : kPoseConnections) {
    const auto & a = candidates[edge.first];
    const auto & b = candidates[edge.second];
    if (!a.valid || !b.valid) {continue;}

    // Linearly interpolate between the two joint positions, skipping the
    // endpoints themselves (already emitted as joint points).
    for (int s = 1; s < steps; ++s) {
      const float t = static_cast<float>(s) / static_cast<float>(steps);
      const Eigen::Vector3f p = a.point_lidar_frame + t * (b.point_lidar_frame - a.point_lidar_frame);
      // Tag bone points with id 200 so they're visually distinguishable
      // (e.g. a different color) from actual joints in RViz.
      out_points.emplace_back(p.x(), p.y(), p.z(), 200.0F);
    }
  }
}

// ---------------------------------------------------------------------
void LidarSkeletonFusionNode::publishSkeletonCloud(
  const std::vector<Eigen::Vector4f> & points,
  const std_msgs::msg::Header & header)
{
  sensor_msgs::msg::PointCloud2 cloud_msg;
  cloud_msg.header = header;
  cloud_msg.header.frame_id = lidar_frame_;  // points are kept in the LiDAR frame
  cloud_msg.height = 1;
  cloud_msg.width = static_cast<uint32_t>(points.size());
  cloud_msg.is_bigendian = false;
  cloud_msg.is_dense = true;

  sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
  modifier.setPointCloud2Fields(
    4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
    sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32,
    "joint_id", 1, sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(points.size());

  sensor_msgs::PointCloud2Iterator<float> out_x(cloud_msg, "x");
  sensor_msgs::PointCloud2Iterator<float> out_y(cloud_msg, "y");
  sensor_msgs::PointCloud2Iterator<float> out_z(cloud_msg, "z");
  sensor_msgs::PointCloud2Iterator<float> out_id(cloud_msg, "joint_id");

  for (const auto & p : points) {
    *out_x = p.x();
    *out_y = p.y();
    *out_z = p.z();
    *out_id = p.w();
    ++out_x; ++out_y; ++out_z; ++out_id;
  }

  skeleton_pub_->publish(cloud_msg);
}

}  // namespace lidar_skeleton_fusion
