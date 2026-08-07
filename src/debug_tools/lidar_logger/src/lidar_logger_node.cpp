#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include <filesystem>
#include <fstream>

class LidarLogger : public rclcpp::Node {
public:
    LidarLogger() : Node("lidar_logger") {
        scan_sub = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10, std::bind(&LidarLogger::lidarCallback, this, std::placeholders::_1));
        openCSVFile();
    }
    ~LidarLogger() {
        closeCSVFile();
    }
private:
    void lidarCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "time: %f Received LIDAR scan with %zu ranges", msg->scan_time,
                    msg->ranges.size());

        // データの書き込み
        if(csv_file_.is_open()) {
            csv_file_ << msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9 << ","
                      << msg->angle_min << ","
                      << msg->angle_max << ","
                      << msg->angle_increment << ","
                      << msg->time_increment << ","
                      << msg->scan_time << ","
                      << msg->range_min << ","
                      << msg->range_max;

            for (const auto & range : msg->ranges) {
                csv_file_ << "," << range;
            }
            csv_file_ << "\n";
            // 定期的にフラッシュ (100Hzなので100回=1秒ごと)
            static int flush_counter = 0;
            if (++flush_counter >= 100) {
                csv_file_.flush();
                flush_counter = 0;
            }
        }
        
    };

    void openCSVFile() {
        // logs フォルダが存在しない場合は作成
        std::filesystem::path log_dir = "logs";
        if (!std::filesystem::exists(log_dir)) {
            std::filesystem::create_directories(log_dir);
            RCLCPP_INFO(this->get_logger(), "Created logs directory");
        }

        // タイムスタンプ付きファイル名を生成
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        std::stringstream ss;
        ss << "logs/lidar_data_" << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S") << ".csv";

        csv_file_.open(ss.str(), std::ios::out);
        if (!csv_file_.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open CSV file for writing");
            return;
        }
        // ヘッダー書き込み
        csv_file_
            << "timestamp,angle_min,angle_max,angle_increment,time_increment,scan_time,range_min,range_max,ranges\n";
        csv_file_.flush();
        RCLCPP_INFO(this->get_logger(), "CSV file opened for writing");
    }
    void closeCSVFile() {
        if (csv_file_.is_open()) {
            csv_file_.close();
            RCLCPP_INFO(this->get_logger(), "CSV file closed");
        }
    }
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub;

    std::ofstream csv_file_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LidarLogger>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
