#include <filesystem>
#include <fstream>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sstream>
#include <vector>

class CsvToRvizNode : public rclcpp::Node {
public:
    CsvToRvizNode() : Node("csv_to_rviz_node") {
        publisher_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan", 10);

        // 10Hzで読み込んで送信
        timer_ =
            this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&CsvToRvizNode::publish_next_scan, this));
    }

    // ファイルを選択して開く
    bool SelectFileDialog() {
        std::array<char, 128> buffer;
        std::string file_path;
        std::string command = "zenity --file-selection --title=\"Select CSV File\"";
        std::unique_ptr<FILE, decltype(&pclose)> file_pipe(popen(command.c_str(), "r"), pclose);
        if (!file_pipe) {
            RCLCPP_ERROR(this->get_logger(), "Failed to run file selection dialog");
            return false;
        }
        while (fgets(buffer.data(), buffer.size(), file_pipe.get()) != nullptr) {
            file_path+= buffer.data();
        }
        file_path.resize(std::char_traits<char>::length(file_path.data()));
        file_path.erase(std::remove(file_path.begin(), file_path.end(), '\n'), file_path.end());

        if (file_path.empty()) {
            RCLCPP_ERROR(this->get_logger(), "CSVファイルが選択されませんでした。ノードを終了します。");
            rclcpp::shutdown();
            return false;
        }
        file_.open(file_path);
        if (!file_.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "CSVファイルを開けませんでした: %s", file_path.c_str());
            rclcpp::shutdown();
            return false;
        }
        // 起動時に最初の1行（ヘッダ）だけを読み飛ばす
        std::string header;
        if (std::getline(file_, header)) {
            RCLCPP_INFO(this->get_logger(), "ヘッダ行をスキップしました: %s", header.c_str());
        }
        return true;
    }

private:
    void publish_next_scan() {
        std::string line;
        // 次の1行を読み込む。ファイルの終端に達したら最初に戻る
        if (!std::getline(file_, line)) {
            RCLCPP_INFO(this->get_logger(), "ファイルの終端に達したため、最初に戻ります");
            file_.clear();
            file_.seekg(0);
            std::getline(file_, line); // ヘッダを再度スキップ
            if (!std::getline(file_, line))
                return;
        }

        if (line.empty())
            return;

        std::stringstream ss(line);
        std::string val;

        auto scan_msg = std::make_shared<sensor_msgs::msg::LaserScan>();

        // timestamp
        if (std::getline(ss, val, ',')) {
        }
        // angle_min
        if (std::getline(ss, val, ','))
            scan_msg->angle_min = std::stof(val);
        // angle_max
        if (std::getline(ss, val, ','))
            scan_msg->angle_max = std::stof(val);
        // angle_increment
        if (std::getline(ss, val, ','))
            scan_msg->angle_increment = std::stof(val);
        // time_increment
        if (std::getline(ss, val, ','))
            scan_msg->time_increment = std::stof(val);
        // scan_time
        if (std::getline(ss, val, ','))
            scan_msg->scan_time = std::stof(val);
        // range_min
        if (std::getline(ss, val, ','))
            scan_msg->range_min = std::stof(val);
        // range_max
        if (std::getline(ss, val, ','))
            scan_msg->range_max = std::stof(val);

        // 9. 残りの列はすべて ranges データの配列
        while (std::getline(ss, val, ',')) {
            try {
                scan_msg->ranges.push_back(std::stof(val));
            } catch (...) {
                // 数値変換できない文字はスキップ
            }
        }
        // rviz2でエラーが出るため、少し過去にする
        double scan_duration_sec = 0.0;
        if (scan_msg->ranges.size() > 1 && scan_msg->time_increment > 0.0f) {
            scan_duration_sec = static_cast<double>(scan_msg->ranges.size() - 1) * static_cast<double>(scan_msg->time_increment);
        }
        double margin_sec = 0.02;
        scan_msg->header.stamp = this->now() - rclcpp::Duration::from_seconds(scan_duration_sec + margin_sec);
        scan_msg->header.frame_id = "laser";
        publisher_->publish(*scan_msg);
    }

    std::ifstream file_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CsvToRvizNode>();
    // ファイル選択
    if (!node->SelectFileDialog()) {
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}