#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "gazebo_msgs/srv/delete_entity.hpp"
#include "gazebo_msgs/srv/spawn_entity.hpp"
#include "gazebo_msgs/srv/set_entity_state.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using SetEntityState = gazebo_msgs::srv::SetEntityState;

class Nav2TestCommander : public rclcpp::Node {
public:
    Nav2TestCommander() : Node("nav2_test_commander") {
        trial_ = 1;
        max_ = 10;
        succeed_count_ = 0;
        client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
        gazebo_client_ = this->create_client<SetEntityState>("/gazebo/set_entity_state");
        RCLCPP_INFO(this->get_logger(), "Nav2TestCommander started");
        timer_ = this->create_wall_timer(
            std::chrono::seconds(2), [this]() {
                timer_->cancel();
                // デッドロック回避のため、スレッドを分ける
                worker_thread_ = std::thread(&Nav2TestCommander::run, this);
            }
        );
    }

    ~Nav2TestCommander() {
        if (worker_thread_.joinable()) {
            worker_thread_.join();
        }
    }

private:
    void run() {
        // 初期位置に移動
        RCLCPP_INFO(this->get_logger(), "start run");
        std::cout << "Waiting for Gazebo teleportation to complete..." << std::endl;
        auto dummy_node = std::make_shared<rclcpp::Node>("teleport_wait_helper");
        if (gazebo_client_->wait_for_service(std::chrono::seconds(2))) {
            auto req = std::make_shared<SetEntityState::Request>();
            req->state.name = "robot";
            req->state.pose.position.x = 0.0;
            req->state.pose.position.y = 0.0;
            req->state.pose.orientation.w = 1.0;
            req->state.reference_frame = "world";
            auto future_result = gazebo_client_->async_send_request(req);
            if (rclcpp::spin_until_future_complete(dummy_node->get_node_base_interface(), future_result) == rclcpp::FutureReturnCode::SUCCESS) {
                RCLCPP_INFO(this->get_logger(), "Gazebo teleportation successful.");
            } else {
                RCLCPP_ERROR(this->get_logger(), "Gazebo SetEntityState service is unavailable.");
            }
        }
        std::this_thread::sleep_for(std::chrono::seconds(2));

        if (!client_->wait_for_action_server(std::chrono::seconds(5))) {
            RCLCPP_ERROR(this->get_logger(), "Nav2サーバーが見つかりません。");
        }
        
        // ゴールを設定
        auto goal = NavigateToPose::Goal();
        goal.pose.header.frame_id = "map";
        goal.pose.pose.position.x = 2.0;
        goal.pose.pose.position.y = -2.0;
        double degree = -90.0;
        double radian = degree * M_PI / 180.0;
        goal.pose.pose.orientation.z = sin(radian / 2.0);
        goal.pose.pose.orientation.w = cos(radian / 2.0);

        auto opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        opts.result_callback = [this](const auto & result) {
            switch(result.code) {
                case rclcpp_action::ResultCode::SUCCEEDED:
                    std::cout << "SUCCEEDED" << std::endl;
                    this->succeed_count_++;
                    break;
                case rclcpp_action::ResultCode::ABORTED:
                    std::cout << "ABORTED" << std::endl;
                    break;
                case rclcpp_action::ResultCode::CANCELED:
                    std::cout << "CANCELED" << std::endl;
                    break;
                default:
                    std::cout << "ERROR" << std::endl;
                    break;
            }
            std::cout << "進捗: " << this->succeed_count_ << " / " 
                            << this->trial_ << " / " 
                            << this->max_ << " (成功 / 実行 / 総回数)" << std::endl;

            if(++trial_ > max_) {
                std::cout << "" << std::endl;
                rclcpp::shutdown();
            } else {
                std::this_thread::sleep_for(std::chrono::seconds(2));
                run();
            }
        };

        client_->async_send_goal(goal, opts);
    }

    rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
    rclcpp::Client<SetEntityState>::SharedPtr gazebo_client_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::thread worker_thread_;
    int trial_, max_, succeed_count_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Nav2TestCommander>());
    return 0;
}