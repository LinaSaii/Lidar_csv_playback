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
#include <memory>
#include "std_msgs/msg/string.hpp"
using namespace std::chrono_literals;

class LidarCsvPublisher : public rclcpp::Node
{
public:
   LidarCsvPublisher()
    : Node("lidar_csv_publisher"), frame_index_(0), playback_complete_(false), current_segment_(0)
{
    this->declare_parameter<std::string>("csv_folder", "/home/farness/Bureau/New_Datasets/dataset/Lidar/partall");
    this->declare_parameter<std::string>("topic_name", "/frames");
    this->declare_parameter<std::string>("frame_id", "lidar");
    
    folder_path_ = this->get_parameter("csv_folder").as_string();
    topic_name_ = this->get_parameter("topic_name").as_string();
    frame_id_ = this->get_parameter("frame_id").as_string();

    // Load all CSV files
    std::vector<std::string> all_csv_files;
    for (const auto &entry : std::filesystem::directory_iterator(folder_path_)) {
        if (entry.path().extension() == ".csv") {
            all_csv_files.push_back(entry.path().string());
        }
    }

    if (all_csv_files.empty()) {
        RCLCPP_ERROR(this->get_logger(), "No CSV files found in folder: %s", folder_path_.c_str());
        return;
    }

    // Sort all files
    std::sort(all_csv_files.begin(), all_csv_files.end());
    size_t total_frames = all_csv_files.size();
    
    // YOUR SPECIFIC BOUNDARIES
    // Segment 0: frames 0 to 270 (271 frames)
    // Segment 1: frames 271 to 446 (176 frames)
    num_segments_ = 2;
    segment_boundaries_.resize(3);
    segment_boundaries_[0] = 0;    // Segment 0 start
    segment_boundaries_[1] = 200;  // Segment 1 start (Segment 0 end + 1)
    segment_boundaries_[2] = 445;  // End (Segment 1 end + 1)
    
    // Validate boundaries
    if (segment_boundaries_[2] > total_frames) {
        RCLCPP_WARN(this->get_logger(),
                   "Requested 444 frames but only have %ld. Adjusting...", 
                   total_frames);
        segment_boundaries_[2] = total_frames;
    }
    
    // Calculate actual frame counts
    size_t segment0_frames = segment_boundaries_[1] - segment_boundaries_[0];
    size_t segment1_frames = segment_boundaries_[2] - segment_boundaries_[1];
    
    // Initialize current segment files
    initialize_current_segment();

    publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(topic_name_, 12.5);
    segment_info_pub_ = this->create_publisher<std_msgs::msg::String>("segment_info", 1);
    timer_ = this->create_wall_timer(100ms, std::bind(&LidarCsvPublisher::publish_next_frame, this));

    RCLCPP_INFO(this->get_logger(), "Loaded %ld total CSV frames", total_frames);
    RCLCPP_INFO(this->get_logger(), "Segment 0: frames 0-270 (%ld frames)", segment0_frames);
    RCLCPP_INFO(this->get_logger(), "Segment 1: frames 271-444 (%ld frames)", segment1_frames);
}

private:
    void initialize_current_segment()
    {
        // Load all files again to get current segment
        std::vector<std::string> all_csv_files;
        for (const auto &entry : std::filesystem::directory_iterator(folder_path_)) {
            if (entry.path().extension() == ".csv") {
                all_csv_files.push_back(entry.path().string());
            }
        }
        std::sort(all_csv_files.begin(), all_csv_files.end());

        // Get files for current segment
        size_t start_idx = segment_boundaries_[current_segment_];
        size_t end_idx = segment_boundaries_[current_segment_ + 1];
        
        csv_files_.clear();
        for (size_t i = start_idx; i < end_idx; ++i) {
            csv_files_.push_back(all_csv_files[i]);
        }

        frame_index_ = 0;
        playback_complete_ = false;

        RCLCPP_INFO(this->get_logger(),
                   "Initialized segment %d with %ld frames",
                   current_segment_ , csv_files_.size());
    }

    void publish_segment_info(const std::string& info)
    {
        auto msg = std::make_unique<std_msgs::msg::String>();
        msg->data = info;
        segment_info_pub_->publish(std::move(msg));
    }

    void publish_next_frame()
    {
        if (csv_files_.empty() || playback_complete_) {
            // Try to move to next segment
            if (current_segment_ < num_segments_ - 1) {
                current_segment_++;
                initialize_current_segment();
                
                // Publish segment change info with segment number and frame range
                std::stringstream ss;
                ss << "SEGMENT_CHANGE:" << current_segment_ << ":"
                   << segment_boundaries_[current_segment_] << ":"
                   << segment_boundaries_[current_segment_ + 1];
                publish_segment_info(ss.str());
                
                RCLCPP_INFO(this->get_logger(),
                           "Switched to segment %d/%d (frames %ld to %ld)",
                           current_segment_ , num_segments_,
                           segment_boundaries_[current_segment_],
                           segment_boundaries_[current_segment_ + 1] - 1);
                
                // Resume publishing
                timer_->reset();
                return;
            } else {
                // All segments complete
                RCLCPP_INFO(this->get_logger(), "All segments complete! Published all frames.");
                timer_->cancel();
                return;
            }
        }

        if (frame_index_ >= csv_files_.size()) {
            // Current segment complete - stop publishing for this segment
            playback_complete_ = true;
            RCLCPP_INFO(this->get_logger(), "Segment %d complete! Published %ld frames.",
                       current_segment_ , csv_files_.size());
            
            // Publish segment completion info
            std::stringstream ss;
            ss << "SEGMENT_COMPLETE:" << current_segment_;
            publish_segment_info(ss.str());
            
            return;
        }

        std::string filename = csv_files_[frame_index_++];
        sensor_msgs::msg::PointCloud2 cloud_msg;

        if (!load_csv_to_pointcloud(filename, cloud_msg)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to load CSV: %s", filename.c_str());
            return;
        }

        // Add segment info to point cloud header
        std::stringstream frame_id_with_segment;
        frame_id_with_segment << frame_id_ << "_seg" << current_segment_;
        
        cloud_msg.header.stamp = this->now();
        cloud_msg.header.frame_id = frame_id_with_segment.str();

        publisher_->publish(cloud_msg);

        RCLCPP_DEBUG(this->get_logger(), "Published frame %ld/%ld from segment %d: %s",
                    frame_index_, csv_files_.size(), current_segment_ , filename.c_str());

        // Publish frame info with segment context
        if (frame_index_ % 10 == 0 || frame_index_ == csv_files_.size()) {
            std::stringstream ss;
            ss << "FRAME:" << current_segment_ << ":" << frame_index_ << ":" << csv_files_.size();
            publish_segment_info(ss.str());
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
    std::vector<size_t> segment_boundaries_;
    std::string folder_path_;
    std::string topic_name_;
    std::string frame_id_;
    size_t frame_index_;
    bool playback_complete_;
    int current_segment_;
    int num_segments_;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr segment_info_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LidarCsvPublisher>());
    rclcpp::shutdown();
    return 0;
}

