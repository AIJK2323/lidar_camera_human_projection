#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <fstream>
#include <string>

class PointCloudLogger : public rclcpp::Node
{
public:
    PointCloudLogger()
        : Node("pointcloud_logger")
    {
        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/skeleton_3d",  **Topics can be changed 
            10,
            std::bind(&PointCloudLogger::callback, this, std::placeholders::_1));

        file_.open("lidar_points.csv");

        if (!file_.is_open())
        {
            RCLCPP_ERROR(get_logger(), "Failed to open CSV file.");
            return;
        }

        file_ << "x,y,z\n";

        RCLCPP_INFO(get_logger(), "Logging point cloud to lidar_points.csv");
    }

    ~PointCloudLogger()
    {
        if (file_.is_open())
            file_.close();
    }

private:
    void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
        sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

        size_t count = 0;

        for (; iter_x != iter_x.end();
             ++iter_x, ++iter_y, ++iter_z)
        {
            file_
                << *iter_x << ","
                << *iter_y << ","
                << *iter_z << "\n";

            count++;
        }

        file_.flush();

        RCLCPP_INFO(
            get_logger(),
            "Logged %zu points",
            count);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;

    std::ofstream file_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(std::make_shared<PointCloudLogger>());

    rclcpp::shutdown();

    return 0;
}
