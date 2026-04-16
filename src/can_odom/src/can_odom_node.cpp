#include <can_msgs/msg/frame.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include <algorithm>
#include <cstdint>
#include <cstring>

class CanOdomNode : public rclcpp::Node {
public:
    CanOdomNode() : Node("can_odom_node") {
        // パラメータ宣言
        this->declare_parameter<int64_t>("can_id", static_cast<int64_t>(0x300));
        this->declare_parameter<double>("wheel_base", 0.5); // ホイールベース [m]

        // パラメータ取得
        int64_t id = 0;
        this->get_parameter("can_id", id);
        can_id_ = static_cast<uint32_t>(id);
        this->get_parameter("wheel_base", wheel_base_);

        sub_ = this->create_subscription<can_msgs::msg::Frame>(
            "can_rx", 10, [this](const can_msgs::msg::Frame &msg) { can_frame_cb(msg); });

        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);

        RCLCPP_INFO(this->get_logger(), "can_odom_node started; listening for CAN ID: 0x%X", can_id_);
    }

private:
    void can_frame_cb(const can_msgs::msg::Frame &msg) {
        if (msg.id != can_id_) {
            return;
        }
        float left_vel = 0.0f;
        float right_vel = 0.0f;
        // 速度データ：左右2つのfloat (4バイトずつ)
        std::memcpy(&left_vel, &msg.data[0], sizeof(float));
        std::memcpy(&right_vel, &msg.data[4], sizeof(float));
        publish_odometry(left_vel, right_vel);
    }

    void publish_odometry(double left_vel, double right_vel) {
        auto current_time = this->get_clock()->now();
        double dt = (current_time - last_time_).seconds();
        last_time_ = current_time;

        double left_distance = left_vel;
        double right_distance = right_vel;

        // オドメトリの計算（単純な差動二輪モデル）
        double linear_velocity = (left_distance + right_distance) / 2.0;
        double angular_velocity = (right_distance - left_distance) / wheel_base_;

        // 位置の積分（移動量を計算して現在の座標を更新）
        double delta_x = linear_velocity * cos(theta_) * dt;
        double delta_y = linear_velocity * sin(theta_) * dt;
        double delta_th = angular_velocity * dt;
        x_ += delta_x; y_ += delta_y; theta_ += delta_th;

        // オドメトリメッセージの作成と配信
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = this->get_clock()->now();
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_link";
        odom_msg.twist.twist.linear.x = linear_velocity;
        odom_msg.twist.twist.angular.z = angular_velocity;

        odom_pub_->publish(odom_msg);
    }

    uint32_t can_id_;
    double wheel_base_;
    double x_ = 0.0;
    double y_ = 0.0;
    double theta_ = 0.0;
    rclcpp::Time last_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);

    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CanOdomNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}