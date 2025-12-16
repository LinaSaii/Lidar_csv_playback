#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <fstream>
#include <sstream>
#include <vector>
#include <array>
#include <string>
#include <filesystem>
#include <algorithm>

using namespace std::chrono_literals;

class LidarCsvPublisher : public rclcpp::Node
{
public:
    LidarCsvPublisher()
        : Node("lidar_csv_publisher"), frame_index_(0), playback_complete_(false)
    {
        this->declare_parameter<std::string>("csv_folder", "/home/farness/Bureau/New_Datasets/dataset/Lidar/partzwei");
        this->declare_parameter<std::string>("topic_name", "/frames");
        this->declare_parameter<std::string>("frame_id", "lidar");

        folder_path_ = this->get_parameter("csv_folder").as_string();
        topic_name_ = this->get_parameter("topic_name").as_string();
        frame_id_ = this->get_parameter("frame_id").as_string();

        // Load CSV files
        for (const auto &entry : std::filesystem::directory_iterator(folder_path_)) {
            if (entry.path().extension() == ".csv") {
                csv_files_.push_back(entry.path().string());
            }
        }

        if (csv_files_.empty()) {
            RCLCPP_ERROR(this->get_logger(), "No CSV files found in folder: %s", folder_path_.c_str());
            return;
        }

        std::sort(csv_files_.begin(), csv_files_.end());

        publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(topic_name_, 12.5);

        timer_ = this->create_wall_timer(
            100ms, std::bind(&LidarCsvPublisher::publish_next_frame, this));

        RCLCPP_INFO(this->get_logger(),
                    "Loaded %ld CSV frames from %s", csv_files_.size(), folder_path_.c_str());
    }

private:
    void publish_next_frame()
    {
        if (csv_files_.empty() || playback_complete_) return;

        if (frame_index_ >= csv_files_.size()) {
            // Playback complete - stop publishing
            playback_complete_ = true;
            RCLCPP_INFO(this->get_logger(), "Playback complete! Published all %ld frames.", csv_files_.size());
            timer_->cancel(); // Stop the timer
            return;
        }

        std::string filename = csv_files_[frame_index_++];
        sensor_msgs::msg::PointCloud2 cloud_msg;

        if (!load_csv_to_pointcloud(filename, cloud_msg)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to load CSV: %s", filename.c_str());
            return;
        }

        cloud_msg.header.stamp = this->now();
        cloud_msg.header.frame_id = frame_id_;

        publisher_->publish(cloud_msg);

        RCLCPP_INFO(this->get_logger(), "Published frame: %s (%d points)", filename.c_str(), cloud_msg.width);

        // Check if this was the last frame
        if (frame_index_ >= csv_files_.size()) {
            playback_complete_ = true;
            RCLCPP_INFO(this->get_logger(), "Playback complete! Published all %ld frames.", csv_files_.size());
            timer_->cancel(); // Stop the timer
        }
    }

    bool load_csv_to_pointcloud(const std::string &filename, sensor_msgs::msg::PointCloud2 &cloud_msg)
    {
        std::ifstream file(filename);
        if (!file.is_open()) return false;

        std::string line;
        std::vector<std::array<float, 4>> points;

        // Skip header
        std::getline(file, line);

        while (std::getline(file, line)) {
            std::stringstream ss(line);
            std::string item;
            std::array<float, 4> p;

            try {
                std::getline(ss, item, ','); p[0] = std::stof(item);
                std::getline(ss, item, ','); p[1] = std::stof(item);
                std::getline(ss, item, ','); p[2] = std::stof(item);
                std::getline(ss, item, ','); p[3] = std::stof(item);
            } catch (const std::exception &e) {
                RCLCPP_WARN(this->get_logger(), "Skipping invalid line in CSV: %s", line.c_str());
                continue;
            }

            points.push_back(p);
        }
        file.close();

        cloud_msg.height = 1;
        cloud_msg.width = points.size();
        cloud_msg.is_dense = false;
        cloud_msg.is_bigendian = false;

        cloud_msg.fields.resize(4);
        std::array<std::string, 4> names = {"x", "y", "z", "radial_vel"};
        for (size_t i = 0; i < 4; ++i) {
            cloud_msg.fields[i].name = names[i];
            cloud_msg.fields[i].offset = i * 4;
            cloud_msg.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
            cloud_msg.fields[i].count = 1;
        }

        cloud_msg.point_step = 4 * 4; // 4 floats * 4 bytes
        cloud_msg.row_step = cloud_msg.point_step * cloud_msg.width;
        cloud_msg.data.resize(cloud_msg.row_step);

        sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg, "z");
        sensor_msgs::PointCloud2Iterator<float> iter_r(cloud_msg, "radial_vel");

        for (const auto &p : points) {
            *iter_x = p[0];
            *iter_y = p[1];
            *iter_z = p[2];
            *iter_r = p[3];
            ++iter_x; ++iter_y; ++iter_z; ++iter_r;
        }

        return true;
    }

    std::vector<std::string> csv_files_;
    std::string folder_path_;
    std::string topic_name_;
    std::string frame_id_;
    size_t frame_index_;
    bool playback_complete_;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LidarCsvPublisher>());
    rclcpp::shutdown();
    return 0;
}
