#pragma once

#include <algorithm>
#include <filesystem>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <waypoint_msgs/msg/waypoint.hpp>  // custom msg

#include "reference_waypoint_loader/rapidcsv.h"
#include "reference_waypoint_loader/tinycolormap.hpp"

namespace planning {

class ReferenceWaypointLoader : public rclcpp::Node {
public:
    ReferenceWaypointLoader();
    ~ReferenceWaypointLoader(){};

private:
    /* publisher */
    rclcpp::Publisher<waypoint_msgs::msg::Waypoint>::SharedPtr reference_waypoint_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr reference_path_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr reference_rvizmarker_pub_;

    /* system params */
    std::string csv_waypoint_;
    std::string map_frame_;
    std::string topic_name_waypoint_;
    std::string topic_name_path_;
    std::string topic_name_rviz_waypoint_marker_;
    std::string ref_x_label_;
    std::string ref_y_label_;
    std::string ref_v_label_;
    float ref_v_scale_;
    float scaled_v_min_;
    float scaled_v_max_;
};

}  // namespace planning