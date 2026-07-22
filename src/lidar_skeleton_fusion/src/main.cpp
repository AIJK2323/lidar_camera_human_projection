#include <rclcpp/rclcpp.hpp>

#include "lidar_skeleton_fusion/lidar_skeleton_fusion_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  auto node = std::make_shared<lidar_skeleton_fusion::LidarSkeletonFusionNode>(options);

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
