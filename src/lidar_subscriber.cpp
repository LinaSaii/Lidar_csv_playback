#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <algorithm>

class LidarSubscriber : public rclcpp::Node
{
public:
    LidarSubscriber() : Node("lidar_subscriber")
    {
        this->declare_parameter<std::string>("topic_name", "lidar_frame");
        std::string topic_name = this->get_parameter("topic_name").as_string();

        sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            topic_name, 10,
            std::bind(&LidarSubscriber::callback, this, std::placeholders::_1));
    }

private:
    void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "Received PointCloud2 with %u points", msg->width);

        sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
        sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

        size_t count = std::min<size_t>(5, msg->width); // print first 5 points
        for (size_t i = 0; i < count; ++i, ++iter_x, ++iter_y, ++iter_z)
        {
            RCLCPP_INFO(this->get_logger(), "Point %zu: [%.2f, %.2f, %.2f]", i, *iter_x, *iter_y, *iter_z);
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LidarSubscriber>());
    rclcpp::shutdown();
    return 0;
}
