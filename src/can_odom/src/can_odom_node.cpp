#include <can_msgs/msg/frame.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include <cstdint>
#include <cstring>

class CanOdomNode : public rclcpp::Node {
public:
    CanOdomNode() : Node("can_odom_node"), last_time_(this->get_clock()->now()) {
        // パラメータ宣言
        this->declare_parameter<int64_t>("can_id", static_cast<int64_t>(0x300));
        this->declare_parameter<double>("wheel_separation", 0.34);
        this->declare_parameter<double>("x", 0.0);
        this->declare_parameter<double>("y", 0.0);
        this->declare_parameter<double>("theta", 0.0);

        // パラメータ取得
        int64_t id = 0;
        this->get_parameter("can_id", id);
        can_id_ = static_cast<uint32_t>(id);
        this->get_parameter("wheel_separation", wheel_separation_);
        this->get_parameter("x", x_);
        this->get_parameter("y", y_);
        this->get_parameter("theta", theta_);

        sub_ = this->create_subscription<can_msgs::msg::Frame>(
            "can_rx", 10, [this](const can_msgs::msg::Frame &msg) { can_frame_cb(msg); });

        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        timer_ = this->create_wall_timer(std::chrono::milliseconds(20), [this]() { publish_tf(); });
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
        // 右は逆向きのため符号を反転
        publish_odometry(left_vel, -right_vel);
    }

    void publish_odometry(double left_vel, double right_vel) {
        auto current_time = this->get_clock()->now();
        double dt = (current_time - last_time_).seconds();
        last_time_ = current_time;

        if (dt <= 0.0 || dt > 1.0) {
            last_time_ = current_time;
            return;
        }

        // オドメトリの計算（単純な差動二輪モデル）
        double linear_velocity = (left_vel + right_vel) / 2.0;
        double angular_velocity = (right_vel - left_vel) / wheel_separation_;

        // 位置の積分（移動量を計算して現在の座標を更新）
        double delta_x = linear_velocity * cos(theta_) * dt;
        double delta_y = linear_velocity * sin(theta_) * dt;
        double delta_th = angular_velocity * dt;
        x_ += delta_x;
        y_ += delta_y;
        theta_ += delta_th;

        RCLCPP_INFO(this->get_logger(), "Position: (%.2f, %.2f, %.2f)", x_, y_, theta_);

        // オドメトリメッセージの作成と配信
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = this->get_clock()->now();
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_footprint";
        odom_msg.twist.twist.linear.x = linear_velocity;
        odom_msg.twist.twist.angular.z = angular_velocity;
        odom_msg.pose.covariance[0] = 0.3; // xの位置の共分散
        odom_msg.pose.covariance[7] = 0.3; // yの位置の共分散
        odom_msg.pose.covariance[35] = 0.3; // thetaの共分散

        odom_pub_->publish(odom_msg);
    }

    void publish_tf() {
        // 移動距離の推定
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = this->get_clock()->now();
        tf_msg.header.frame_id = "odom";
        tf_msg.child_frame_id = "base_footprint";
        tf_msg.transform.translation.x = x_;
        tf_msg.transform.translation.y = y_;
        tf_msg.transform.translation.z = 0.0;
        tf_msg.transform.rotation.z = sin(theta_ / 2.0);
        tf_msg.transform.rotation.w = cos(theta_ / 2.0);
        tf_broadcaster_->sendTransform(tf_msg);
    }

    uint32_t can_id_;
    double wheel_separation_;
    double x_;
    double y_;
    double theta_;
    rclcpp::Time last_time_;

    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CanOdomNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}