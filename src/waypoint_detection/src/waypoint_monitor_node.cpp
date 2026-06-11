#include <chrono>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <memory>
#include <string>
#include <vector>
#include <optional>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "nav_msgs/msg/odometry.hpp"

using namespace std::chrono_literals;

class WaypointMonitorNode : public rclcpp::Node {
public:
    WaypointMonitorNode() : Node("waypoint_monitor_node") {
        status_subscriber_ = this->create_subscription<std_msgs::msg::String>(
            "/waypoint_status", 10, std::bind(&WaypointMonitorNode::status_callback, this, std::placeholders::_1));

        odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&WaypointMonitorNode::odom_callback, this, std::placeholders::_1));

        waypoints_ = {{2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}, {0.0, 0.0}, {0.0, 4.0}, {3.0, 4.0}, {0.0, 5.0}, {0.0, 1.0}, {10.0, 7.0}, {10.0, 10.0}};
        
        dashboard_timer_ = this->create_wall_timer(1s, std::bind(&WaypointMonitorNode::print_dashboard, this));

        RCLCPP_INFO(this->get_logger(), "Waypoint Monitor started!");
    }

private:
    struct Point { double x, y; };

    void status_callback(const std_msgs::msg::String::SharedPtr msg) {
        current_status_ = msg->data;
        if (msg->data.find("REACHED") != std::string::npos) {
            waypoints_reached_++;
        }
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        double x = msg->pose.pose.position.x;
        double y = msg->pose.pose.position.y;

        robot_x_ = std::round(x * 100.0) / 100.0;
        robot_y_ = std::round(y * 100.0) / 100.0;

        auto q = msg->pose.pose.orientation;
        double siny = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        robot_yaw_ = std::round(std::atan2(siny, cosy) * 180.0 / M_PI * 10.0) / 10.0;

        if (prev_x_.has_value()) {
            double dx = robot_x_ - prev_x_.value();
            double dy = robot_y_ - prev_y_.value();
            distance_traveled_ += std::sqrt(dx * dx + dy * dy);
        }

        prev_x_ = robot_x_;
        prev_y_ = robot_y_;
    }

    void print_dashboard() {
        size_t total = waypoints_.size();
        size_t remaining = (waypoints_reached_ > total) ? 0 : (total - waypoints_reached_);

        std::cout << "\n" << std::string(60, '=') << std::endl;
        std::cout << "          WAYPOINT NAVIGATION DASHBOARD" << std::endl;
        std::cout << std::string(60, '=') << std::endl;
        std::cout << "  Status    : " << current_status_.substr(0, 55) << std::endl;
        std::cout << "  Position  : X=" << robot_x_ << "m  Y=" << robot_y_ << "m" << std::endl;
        std::cout << "  Heading   : " << robot_yaw_ << "°" << std::endl;
        std::cout << "  Distance  : " << std::fixed << std::setprecision(2) << distance_traveled_ << "m traveled" << std::endl;
        std::cout << "  Progress  : " << waypoints_reached_ << "/" << total << " waypoints reached" << std::endl;
        std::cout << "  Remaining : " << remaining << " waypoints left" << std::endl;
        std::cout << "  Waypoints :" << std::endl;
        for (size_t i = 0; i < total; ++i) {
            char marker = (i < waypoints_reached_) ? 'V' : ((i == waypoints_reached_) ? '>' : 'O');
            std::cout << "    " << marker << " WP" << i + 1 << ": (" << waypoints_[i].x << ", " << waypoints_[i].y << ")" << std::endl;
        }
        std::cout << std::string(60, '=') << std::endl;
    }

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_subscriber_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;
    rclcpp::TimerBase::SharedPtr dashboard_timer_;

    std::vector<Point> waypoints_;
    std::string current_status_ = "Waiting for navigator...";
    double robot_x_ = 0.0, robot_y_ = 0.0, robot_yaw_ = 0.0, distance_traveled_ = 0.0;
    std::optional<double> prev_x_, prev_y_;
    size_t waypoints_reached_ = 0;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<WaypointMonitorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}