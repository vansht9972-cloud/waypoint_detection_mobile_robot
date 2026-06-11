#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class WaypointNavigatorNode : public rclcpp::Node {
public:
    WaypointNavigatorNode() : Node("waypoint_navigator_node") {
        vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        status_publisher_ = this->create_publisher<std_msgs::msg::String>("/waypoint_status", 10);

        odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&WaypointNavigatorNode::odom_callback, this, std::placeholders::_1));

        scan_subscriber_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10, std::bind(&WaypointNavigatorNode::scan_callback, this, std::placeholders::_1));

        waypoints_ = {{2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}, {0.0, 0.0}, {0.0, 4.0}, {3.0, 4.0}, {0.0, 5.0}, {0.0, 1.0}, {10.0, 7.0}, {10.0, 10.0}};

        keep_alive_timer_ = this->create_wall_timer(100ms, std::bind(&WaypointNavigatorNode::keep_alive, this));
        timer_ = this->create_wall_timer(100ms, std::bind(&WaypointNavigatorNode::navigation_loop, this));

        RCLCPP_INFO(this->get_logger(), "Waypoint Navigator with LiDAR started!");
        print_waypoints();
    }

    void stop_robot() {
        if (vel_publisher_) {
            vel_publisher_->publish(geometry_msgs::msg::Twist());
        }
        RCLCPP_INFO(this->get_logger(), "Navigator stopped.");
    }

private:
    struct Point {
        double x;
        double y;
    };

    static constexpr double kPi = 3.14159265358979323846;

    void keep_alive() {
        vel_publisher_->publish(last_cmd_);
    }

    void print_waypoints() {
        RCLCPP_INFO(this->get_logger(), "Total waypoints: %zu", waypoints_.size());
        for (size_t i = 0; i < waypoints_.size(); ++i) {
            RCLCPP_INFO(this->get_logger(), "  Waypoint %zu: (%.1f, %.1f)", i + 1, waypoints_[i].x, waypoints_[i].y);
        }
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        robot_x_ = msg->pose.pose.position.x;
        robot_y_ = msg->pose.pose.position.y;

        const auto & q = msg->pose.pose.orientation;
        const double siny = 2.0 * (q.w * q.z + q.x * q.y);
        const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        robot_yaw_ = std::atan2(siny, cosy);
    }

    double get_zone_min(const std::vector<float> & ranges, size_t start, size_t end) {
        if (ranges.empty()) {
            return 10.0;
        }

        const size_t total = ranges.size();
        start = std::min(start, total);
        end = std::min(end, total);

        double minimum = 10.0;
        bool found_valid = false;

        auto check_range = [&](size_t begin, size_t finish) {
            for (size_t i = begin; i < finish; ++i) {
                const double range = ranges[i];
                if (std::isfinite(range) && range > 0.05) {
                    minimum = std::min(minimum, range);
                    found_valid = true;
                }
            }
        };

        if (start < end) {
            check_range(start, end);
        } else {
            check_range(start, total);
            check_range(0, end);
        }

        return found_valid ? minimum : 10.0;
    }

    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr scan_msg) {
        const auto & ranges = scan_msg->ranges;
        min_front_ = get_zone_min(ranges, 350, 360);
        min_front_ = std::min(min_front_, get_zone_min(ranges, 0, 10));
        min_front_left_ = get_zone_min(ranges, 10, 75);
        min_front_right_ = get_zone_min(ranges, 285, 350);
        min_left_ = get_zone_min(ranges, 75, 160);
        min_right_ = get_zone_min(ranges, 200, 285);
    }

    double get_distance(double goal_x, double goal_y) const {
        const double dx = goal_x - robot_x_;
        const double dy = goal_y - robot_y_;
        return std::sqrt(dx * dx + dy * dy);
    }

    double get_angle_to_goal(double goal_x, double goal_y) const {
        return std::atan2(goal_y - robot_y_, goal_x - robot_x_);
    }

    double normalize_angle(double angle) const {
        while (angle > kPi) {
            angle -= 2.0 * kPi;
        }
        while (angle < -kPi) {
            angle += 2.0 * kPi;
        }
        return angle;
    }

    bool check_obstacle() const {
        return min_front_ < obstacle_stop_dist_ ||
               min_front_left_ < obstacle_diag_dist_ ||
               min_front_right_ < obstacle_diag_dist_;
    }

    std::string format_double(double value, int precision) const {
        std::ostringstream stream;
        stream << std::fixed << std::setprecision(precision) << value;
        return stream.str();
    }

    void publish_status(const std::string & text) {
        auto status = std_msgs::msg::String();
        status.data = text;
        status_publisher_->publish(status);
        RCLCPP_INFO(this->get_logger(), "%s", text.c_str());
    }

    void publish_command(const geometry_msgs::msg::Twist & msg) {
        last_cmd_ = msg;
        vel_publisher_->publish(msg);
    }

    void navigation_loop() {
        auto msg = geometry_msgs::msg::Twist();

        if (current_waypoint_index_ >= waypoints_.size()) {
            publish_command(geometry_msgs::msg::Twist());
            publish_status("ALL WAYPOINTS COMPLETED! Mission success.");
            RCLCPP_INFO(this->get_logger(), "ALL WAYPOINTS COMPLETED!");
            timer_->cancel();
            return;
        }

        const auto goal = waypoints_[current_waypoint_index_];
        const double distance = get_distance(goal.x, goal.y);
        const double angle_to_goal = get_angle_to_goal(goal.x, goal.y);
        const double angle_error = normalize_angle(angle_to_goal - robot_yaw_);

        if (mode_ == "avoid") {
            std::string status_text;

            if (avoid_counter_ > 0) {
                if (!check_obstacle()) {
                    mode_ = "navigate";
                    nav_state_ = "rotating";
                    status_text = "OBSTACLE CLEARED - resuming WP" + std::to_string(current_waypoint_index_ + 1);
                } else {
                    msg.linear.x = 0.15;
                    msg.angular.z = turn_dir_ * angular_speed_;
                    --avoid_counter_;
                    status_text =
                        "AVOIDING OBSTACLE | F:" + format_double(min_front_, 2) +
                        " FL:" + format_double(min_front_left_, 2) +
                        " FR:" + format_double(min_front_right_, 2) +
                        " | counter=" + std::to_string(avoid_counter_);
                }
            } else {
                mode_ = "navigate";
                nav_state_ = "rotating";
                status_text = "AVOIDANCE DONE - resuming navigation";
            }

            publish_command(msg);
            publish_status(status_text);
            return;
        }

        if (check_obstacle() && distance > distance_tolerance_) {
            if (min_front_left_ >= min_front_right_) {
                turn_dir_ = -1.0;
            } else {
                turn_dir_ = 1.0;
            }

            mode_ = "avoid";
            avoid_counter_ = avoid_duration_;
            msg.linear.x = 0.0;
            msg.angular.z = turn_dir_ * angular_speed_;

            const std::string status_text =
                "OBSTACLE DETECTED - AVOIDING | F:" + format_double(min_front_, 2) +
                " WP" + std::to_string(current_waypoint_index_ + 1);
            publish_command(msg);
            publish_status(status_text);
            return;
        }

        if (distance < distance_tolerance_) {
            publish_command(geometry_msgs::msg::Twist());

            RCLCPP_INFO(
                this->get_logger(), "Waypoint %zu REACHED! (%.1f, %.1f)",
                current_waypoint_index_ + 1, goal.x, goal.y);

            const std::string status_text =
                "WAYPOINT " + std::to_string(current_waypoint_index_ + 1) +
                " REACHED | (" + format_double(goal.x, 1) + ", " + format_double(goal.y, 1) +
                ") | Remaining: " + std::to_string(waypoints_.size() - current_waypoint_index_ - 1);
            publish_status(status_text);

            ++current_waypoint_index_;
            nav_state_ = "rotating";
            return;
        }

        std::string status_text;

        if (nav_state_ == "rotating") {
            if (std::abs(angle_error) > angle_tolerance_) {
                msg.linear.x = 0.0;
                msg.angular.z = (angle_error > 0.0) ? angular_speed_ : -angular_speed_;
                status_text =
                    "ROTATING -> WP" + std::to_string(current_waypoint_index_ + 1) +
                    " | err=" + format_double(angle_error * 180.0 / kPi, 1) +
                    " deg dist=" + format_double(distance, 2) + "m";
            } else {
                nav_state_ = "moving";
                status_text = "ALIGNED -> moving to WP" + std::to_string(current_waypoint_index_ + 1);
            }
        } else if (nav_state_ == "moving") {
            if (std::abs(angle_error) > 0.3) {
                nav_state_ = "rotating";
                status_text = "DRIFT DETECTED - re-aligning";
            } else {
                msg.linear.x = linear_speed_;
                msg.angular.z = 1.2 * angle_error;
                status_text =
                    "MOVING -> WP" + std::to_string(current_waypoint_index_ + 1) +
                    " (" + format_double(goal.x, 1) + "," + format_double(goal.y, 1) +
                    ") | dist=" + format_double(distance, 2) +
                    "m | F:" + format_double(min_front_, 2);
            }
        } else {
            nav_state_ = "rotating";
            status_text = "RESETTING NAVIGATION STATE";
        }

        publish_command(msg);
        publish_status(status_text);
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscriber_;
    rclcpp::TimerBase::SharedPtr keep_alive_timer_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::vector<Point> waypoints_;
    size_t current_waypoint_index_ = 0;
    double distance_tolerance_ = 0.2;

    double robot_x_ = 0.0;
    double robot_y_ = 0.0;
    double robot_yaw_ = 0.0;

    double linear_speed_ = 0.5;
    double angular_speed_ = 0.5;
    double angle_tolerance_ = 0.1;

    double min_front_ = 10.0;
    double min_front_left_ = 10.0;
    double min_front_right_ = 10.0;
    double min_left_ = 10.0;
    double min_right_ = 10.0;

    double obstacle_stop_dist_ = 0.7;
    double obstacle_diag_dist_ = 0.55;

    std::string mode_ = "navigate";
    int avoid_counter_ = 0;
    int avoid_duration_ = 15;
    double turn_dir_ = 1.0;

    std::string nav_state_ = "rotating";
    geometry_msgs::msg::Twist last_cmd_;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<WaypointNavigatorNode>();
    rclcpp::spin(node);
    node->stop_robot();
    rclcpp::shutdown();
    return 0;
}
