#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class LaserInterfaceNode : public rclcpp::Node {
public:
    LaserInterfaceNode() : Node("laser_interface_node") {
        // パラメータ宣言
        this->declare_parameter<std::string>("scan_topic", "scan");

        // パラメータ取得
        std::string scan_topic;
        this->get_parameter("scan_topic", scan_topic);

        scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("filtered_scan", rclcpp::SensorDataQoS());
        flipped_scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("flipped_scan", rclcpp::SensorDataQoS());
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            scan_topic, rclcpp::SensorDataQoS(),
            std::bind(&LaserInterfaceNode::lidar_cb, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Laser interface node started; subscribing to '%s', publishing to 'filtered_scan' and 'flipped_scan'",
                    scan_topic.c_str());
    }
private:
    void lidar_cb(const sensor_msgs::msg::LaserScan &msg) {
        auto scan_msg = std::make_unique<sensor_msgs::msg::LaserScan>(msg);
        const std::vector<std::vector<double>> casterPos = 
        { {0.0, 0.18},{0.0, -0.18},{0.4, 0.18},{0.4, -0.18} };
        const double casterRadius = 0.08;
        // ロボットのキャスター部分のレーザースキャンを消す
        for (size_t i = 0; i < scan_msg->ranges.size(); ++i) {
            double angle = scan_msg->angle_min + scan_msg->angle_increment * i;
            double distance = scan_msg->ranges[i];
            double x = distance * std::cos(angle);
            double y = distance * std::sin(angle);

            for (const auto &pos : casterPos) {
                double dx = x - pos[0];
                double dy = y - pos[1];
                double r = std::sqrt(dx * dx + dy * dy);
                if (r < casterRadius) {
                    scan_msg->ranges[i] = std::numeric_limits<float>::quiet_NaN();
                    if (!scan_msg->intensities.empty()) {
                        scan_msg->intensities[i] = 0;
                    }
                    break;
                }
            }
        }
        publish_flipped_scan(*scan_msg);
        scan_pub_->publish(std::move(scan_msg));
    }

    // 非対称なlaserデータを反転する処理をslamが正しくできないため、反転後のデータも送る（frame名も変える）
    void publish_flipped_scan(const sensor_msgs::msg::LaserScan &msg) {
        auto scan_msg = std::make_unique<sensor_msgs::msg::LaserScan>(msg);
        std::reverse(scan_msg->ranges.begin(), scan_msg->ranges.end());
        if (!scan_msg->intensities.empty()) {
            std::reverse(scan_msg->intensities.begin(), scan_msg->intensities.end());
        }
        float old_min = scan_msg->angle_min;
        scan_msg->angle_min = -scan_msg->angle_max;
        scan_msg->angle_max = -old_min;
        scan_msg->header.frame_id = "laser_flipped";
        flipped_scan_pub_->publish(std::move(scan_msg));
        // scan_msg->time_incrementは考慮してない
    }

    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr flipped_scan_pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LaserInterfaceNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
