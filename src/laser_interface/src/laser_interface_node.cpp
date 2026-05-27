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
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            scan_topic, rclcpp::SensorDataQoS(),
            std::bind(&LaserInterfaceNode::lidar_cb, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Laser interface node started; subscribing to '%s', publishing to 'filtered_scan'",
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
        scan_pub_->publish(std::move(scan_msg));
    }

    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LaserInterfaceNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
