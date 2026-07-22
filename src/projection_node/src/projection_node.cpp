#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <cv_bridge/cv_bridge.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>

#include <Eigen/Geometry>

#include <opencv2/core.hpp>

#include <memory>
#include <vector>
#include <mutex>

using std::placeholders::_1;

class ProjectionNode : public rclcpp::Node
{
public:
  ProjectionNode()
  : Node("projection_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/camera/camera/color/image_raw", 10,
      std::bind(&ProjectionNode::imageCallback, this, _1));

    camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/camera/color/camera_info", 10,
      std::bind(&ProjectionNode::cameraInfoCallback, this, _1));

    mask_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/person_mask", 10,
      std::bind(&ProjectionNode::maskCallback, this, _1));

    cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/iv_points", 10,
      std::bind(&ProjectionNode::cloudCallback, this, _1));

    cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/projected_cloud", 10);

    skeleton_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/skeleton_cloud", 10);

    RCLCPP_INFO(this->get_logger(), "Projection node started.");
  }

private:
  ////////////////////////////////////////////////////////////////////
  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    // We only need dimensions here; avoid a full cv_bridge conversion.
    std::lock_guard<std::mutex> lock(state_mutex_);
    image_width_ = msg->width;
    image_height_ = msg->height;
  }

  ////////////////////////////////////////////////////////////////////
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    fx_ = msg->k[0];
    fy_ = msg->k[4];
    cx_ = msg->k[2];
    cy_ = msg->k[5];
    have_camera_info_ = true;
  }

  ////////////////////////////////////////////////////////////////////
  void maskCallback(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "mono8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN(this->get_logger(), "cv_bridge mask conversion failed: %s", e.what());
      return;
    }

    std::lock_guard<std::mutex> lock(state_mutex_);
    // Clone so it stays valid independent of the subscriber's buffer.
    person_mask_ = cv_ptr->image.clone();
    have_mask_ = true;
  }

  ////////////////////////////////////////////////////////////////////
  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
  {
    double fx, fy, cx, cy;
    int width, height;
    cv::Mat mask;
    bool mask_available;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!have_camera_info_ || image_width_ <= 0) {
        return;
      }
      fx = fx_; fy = fy_; cx = cx_; cy = cy_;
      width = image_width_;
      height = image_height_;
      mask_available = have_mask_;
      if (mask_available) {
        mask = person_mask_;  // cv::Mat is ref-counted, cheap copy
      }
    }

    // LiDAR -> camera optical TF
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_buffer_.lookupTransform(
        "camera_color_optical_frame", "seyond", tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "TF unavailable: %s", ex.what());
      return;
    }

    const auto & q = transform.transform.rotation;
    const auto & tr = transform.transform.translation;

    Eigen::Quaternionf quat(
      static_cast<float>(q.w), static_cast<float>(q.x),
      static_cast<float>(q.y), static_cast<float>(q.z));
    Eigen::Matrix3f R = quat.toRotationMatrix();
    Eigen::Vector3f t(
      static_cast<float>(tr.x), static_cast<float>(tr.y), static_cast<float>(tr.z));

    // Iterate the incoming cloud without per-point Python overhead.
    sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");

    const size_t num_points = static_cast<size_t>(msg->width) * msg->height;

    struct OutPoint { float x, y, z, u, v; };
    std::vector<OutPoint> projected_points;
    std::vector<OutPoint> skeleton_points;
    projected_points.reserve(num_points);
    skeleton_points.reserve(num_points / 8);

    size_t front_points = 0;
    size_t image_points = 0;
    size_t human_points = 0;

    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
      const float x = *it_x;
      const float y = *it_y;
      const float z = *it_z;

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }

      Eigen::Vector3f lidar_point(x, y, z);
      Eigen::Vector3f camera_point = R * lidar_point + t;

      const float X = camera_point.x();
      const float Y = camera_point.y();
      const float Z = camera_point.z();

      if (Z <= 0.0f) {
        continue;
      }
      ++front_points;

      const int u = static_cast<int>(fx * X / Z + cx);
      const int v = static_cast<int>(fy * Y / Z + cy);

      if (u >= 0 && u < width && v >= 0 && v < height) {
        OutPoint p{X, Y, Z, static_cast<float>(u), static_cast<float>(v)};
        projected_points.push_back(p);
        ++image_points;

        if (mask_available && mask.at<uint8_t>(v, u) > 0) {
          skeleton_points.push_back(p);
          ++human_points;
        }
      }
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Front points: %zu, Projected points: %zu, Human points: %zu",
      front_points, image_points, human_points);

    if (projected_points.empty()) {
      return;
    }

    publishCloud(cloud_pub_, msg->header, projected_points);

    if (!skeleton_points.empty()) {
      publishCloud(skeleton_pub_, msg->header, skeleton_points);
    }
  }

  ////////////////////////////////////////////////////////////////////
  template <typename PointVec>
  void publishCloud(
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub,
    const std_msgs::msg::Header & in_header,
    const PointVec & points)
  {
    sensor_msgs::msg::PointCloud2 cloud_msg;
    cloud_msg.header = in_header;
    cloud_msg.header.frame_id = "camera_color_optical_frame";

    cloud_msg.height = 1;
    cloud_msg.width = static_cast<uint32_t>(points.size());
    cloud_msg.is_bigendian = false;
    cloud_msg.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
    modifier.setPointCloud2Fields(
      5,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "u", 1, sensor_msgs::msg::PointField::FLOAT32,
      "v", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(points.size());

    sensor_msgs::PointCloud2Iterator<float> out_x(cloud_msg, "x");
    sensor_msgs::PointCloud2Iterator<float> out_y(cloud_msg, "y");
    sensor_msgs::PointCloud2Iterator<float> out_z(cloud_msg, "z");
    sensor_msgs::PointCloud2Iterator<float> out_u(cloud_msg, "u");
    sensor_msgs::PointCloud2Iterator<float> out_v(cloud_msg, "v");

    for (const auto & p : points) {
      *out_x = p.x; *out_y = p.y; *out_z = p.z;
      *out_u = p.u; *out_v = p.v;
      ++out_x; ++out_y; ++out_z; ++out_u; ++out_v;
    }

    pub->publish(cloud_msg);
  }

  // Subscribers / publishers
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr mask_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr skeleton_pub_;

  // TF
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  // Shared state (written by callbacks on possibly different threads
  // depending on the executor, so guarded by a mutex)
  std::mutex state_mutex_;
  double fx_ = 0.0, fy_ = 0.0, cx_ = 0.0, cy_ = 0.0;
  bool have_camera_info_ = false;
  int image_width_ = -1;
  int image_height_ = -1;
  cv::Mat person_mask_;
  bool have_mask_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ProjectionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
