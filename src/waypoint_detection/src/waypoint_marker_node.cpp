#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "std_msgs/msg/color_rgba.hpp"

using namespace std::chrono_literals;

class WaypointMarkerNode : public rclcpp::Node {
public:
    WaypointMarkerNode() : Node("waypoint_marker_node") {
        marker_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/waypoint_markers", 10);
        status_subscriber_ = this->create_subscription<std_msgs::msg::String>(
            "/waypoint_status", 10, std::bind(&WaypointMarkerNode::status_callback, this, std::placeholders::_1));

        waypoints_ = {{2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}, {0.0, 0.0}, {0.0, 4.0}, {3.0, 4.0}, {0.0, 5.0}, {0.0, 1.0}, {10.0, 7.0}, {10.0, 10.0}};
        
        timer_ = this->create_wall_timer(200ms, std::bind(&WaypointMarkerNode::publish_markers, this));
        RCLCPP_INFO(this->get_logger(), "Waypoint Marker Node started!");
    }

private:
    struct Point { double x, y; };

    void status_callback(const std_msgs::msg::String::SharedPtr msg) {
        if (msg->data.find("REACHED") != std::string::npos) {
            waypoints_reached_ = std::min(waypoints_reached_ + 1, (int)waypoints_.size());
            current_target_ = waypoints_reached_;
        }
        if (msg->data.find("ALL WAYPOINTS COMPLETED") != std::string::npos) {
            all_done_ = true;
        }
    }

    visualization_msgs::msg::Marker create_base_marker(int id, std::string ns, int type) {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = "odom";
        m.header.stamp = this->now();
        m.ns = ns;
        m.id = id;
        m.type = type;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.orientation.w = 1.0;
        return m;
    }

    void set_scale(visualization_msgs::msg::Marker & marker, double x, double y, double z) {
        marker.scale.x = x;
        marker.scale.y = y;
        marker.scale.z = z;
    }

    void set_color(visualization_msgs::msg::Marker & marker, float r, float g, float b, float a) {
        marker.color.r = r;
        marker.color.g = g;
        marker.color.b = b;
        marker.color.a = a;
    }

    geometry_msgs::msg::Point make_point(double x, double y, double z) {
        geometry_msgs::msg::Point point;
        point.x = x;
        point.y = y;
        point.z = z;
        return point;
    }

    void publish_markers() {
        visualization_msgs::msg::MarkerArray ma;

        pulse_scale_ += 0.05 * pulse_direction_;
        if (pulse_scale_ > 1.3 || pulse_scale_ < 0.8) pulse_direction_ *= -1;

        for (size_t i = 0; i < waypoints_.size(); ++i) {
            // Sphere Marker
            auto sphere = create_base_marker(i, "waypoints", visualization_msgs::msg::Marker::SPHERE);
            sphere.pose.position.x = waypoints_[i].x;
            sphere.pose.position.y = waypoints_[i].y;
            sphere.pose.position.z = 0.3;

            if ((int)i < waypoints_reached_) 
            {
                set_scale(sphere, 0.3, 0.3, 0.3);
                set_color(sphere, 0.0f, 1.0f, 0.0f, 1.0f);
            } 
            else if ((int)i == current_target_ && !all_done_) 
            {
                double s = 0.35 * pulse_scale_;
                set_scale(sphere, s, s, s);
                set_color(sphere, 0.0f, 1.0f, 1.0f, 1.0f);
            } 
            else 
            {
                set_scale(sphere, 0.25, 0.25, 0.25);
                set_color(sphere, 1.0f, 0.5f, 0.0f, 0.8f);
            }
            ma.markers.push_back(sphere);

            // Label Marker
            auto label = create_base_marker(i + 100, "waypoint_labels", visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
            label.pose.position = make_point(waypoints_[i].x, waypoints_[i].y, 0.65);
            label.scale.z = 0.2;
            set_color(label, 1.0f, 1.0f, 1.0f, 1.0f);
            if ((int)i < waypoints_reached_) label.text = "WP" + std::to_string(i + 1) + " ✓";
            else if ((int)i == current_target_ && !all_done_) label.text = "WP" + std::to_string(i + 1) + " ← TARGET";
            else label.text = "WP" + std::to_string(i + 1);
            ma.markers.push_back(label);

            // Line Marker
            if (i < waypoints_.size() - 1) {
                auto line = create_base_marker(i + 200, "waypoint_path", visualization_msgs::msg::Marker::LINE_STRIP);
                line.scale.x = 0.03;
                line.points.push_back(make_point(waypoints_[i].x, waypoints_[i].y, 0.05));
                line.points.push_back(make_point(waypoints_[i+1].x, waypoints_[i+1].y, 0.05));
                if ((int)i < waypoints_reached_) {
                    set_color(line, 0.0f, 1.0f, 0.0f, 0.8f);
                } else {
                    set_color(line, 0.8f, 0.8f, 0.8f, 0.4f);
                }
                ma.markers.push_back(line);
            }
        }
        marker_publisher_->publish(ma);
    }

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_subscriber_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::vector<Point> waypoints_;
    int waypoints_reached_ = 0, current_target_ = 0, pulse_direction_ = 1;
    double pulse_scale_ = 1.0;
    bool all_done_ = false;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WaypointMarkerNode>());
    rclcpp::shutdown();
    return 0;
}
