#include "reference_waypoint_loader/reference_waypoint_loader.hpp"

namespace planning {

ReferenceWaypointLoader::ReferenceWaypointLoader() : Node("reference_waypoint_loader") {
    this->declare_parameter<std::string>("reference_waypoint_csv", "");
    this->declare_parameter<std::string>("map_frame", "map");
    this->declare_parameter<std::string>("reference_waypoint_topic", "reference_waypoint");
    this->declare_parameter<std::string>("reference_path_topic", "reference_path");
    this->declare_parameter<std::string>("reference_rviz_marker_topic", "rviz_waypoint_marker");
    this->declare_parameter<std::string>("reference_waypoint_x_column_label", "opt_x");
    this->declare_parameter<std::string>("reference_waypoint_y_column_label", "opt_y");
    this->declare_parameter<std::string>("reference_waypoint_v_column_label", "ref_v");
    this->declare_parameter<float>("reference_velocity_scale", 1.0);
    this->declare_parameter<float>("scaled_velocity_min", 0.0);
    this->declare_parameter<float>("scaled_velocity_max", 100.0);

    csv_waypoint_ = this->get_parameter("reference_waypoint_csv").as_string();
    map_frame_ = this->get_parameter("map_frame").as_string();
    topic_name_waypoint_ = this->get_parameter("reference_waypoint_topic").as_string();
    topic_name_path_ = this->get_parameter("reference_path_topic").as_string();
    topic_name_rviz_waypoint_marker_ = this->get_parameter("reference_rviz_marker_topic").as_string();
    ref_x_label_ = this->get_parameter("reference_waypoint_x_column_label").as_string();
    ref_y_label_ = this->get_parameter("reference_waypoint_y_column_label").as_string();
    ref_v_label_ = this->get_parameter("reference_waypoint_v_column_label").as_string();
    ref_v_scale_ = this->get_parameter("reference_velocity_scale").as_double();
    scaled_v_min_ = this->get_parameter("scaled_velocity_min").as_double();
    scaled_v_max_ = this->get_parameter("scaled_velocity_max").as_double();

    if (!std::filesystem::exists(csv_waypoint_)) {
        RCLCPP_ERROR(this->get_logger(), "reference path file does not exist: %s", csv_waypoint_.c_str());
        exit(1);
    }

    // load csv file
    const rapidcsv::Document doc(csv_waypoint_);

    // get csv data
    const std::vector<double> x = doc.GetColumn<double>(ref_x_label_);
    const std::vector<double> y = doc.GetColumn<double>(ref_y_label_);
    const std::vector<double> v = doc.GetColumn<double>(ref_v_label_);
    const double ref_v_max = *max_element(v.begin(), v.end());  // max reference velocity
    const double ref_v_min = *min_element(v.begin(), v.end());  // min reference velocity

    // publish as waypoint_msgs::msg::Waypoint (= List of "Pose + Twist")
    waypoint_msgs::msg::Waypoint reference_waypoint;

    // publish path as well for visualization with nav_msgs::msg::Path (= List of "Pose")
    nav_msgs::msg::Path reference_path;

    // set waypoint header
    reference_waypoint.header.frame_id = map_frame_;
    reference_waypoint.header.stamp = this->now();

    // set path header
    reference_path.header.frame_id = map_frame_;
    reference_path.header.stamp = this->now();

    // declare marker array
    visualization_msgs::msg::MarkerArray polygon_markers;
    polygon_markers.markers.clear();

    // prepare marker template
    int marker_id = 0;
    visualization_msgs::msg::Marker marker_template;
    marker_template.header.frame_id = map_frame_;
    marker_template.header.stamp = rclcpp::Time(0);
    marker_template.ns = "waypoints";
    marker_template.id = marker_id;
    marker_template.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker_template.action = visualization_msgs::msg::Marker::ADD;
    marker_template.pose.position.x = 0.0;
    marker_template.pose.position.y = 0.0;
    marker_template.pose.position.z = 0.01;
    marker_template.pose.orientation.x = 0.0;
    marker_template.pose.orientation.y = 0.0;
    marker_template.pose.orientation.z = 0.0;
    marker_template.pose.orientation.w = 1.0;
    marker_template.scale.x = 0.1;
    marker_template.scale.y = 0.1;
    marker_template.scale.z = 0.1;
    marker_template.color.a = 0.5;
    marker_template.color.r = 1.0;
    marker_template.color.g = 0.0;
    marker_template.color.b = 0.0;

    // initialize buffer to keep previous marker position
    geometry_msgs::msg::Point prev_marker_point;
    prev_marker_point.x = x[0];
    prev_marker_point.y = y[0];
    prev_marker_point.z = 0.0;

    for (int i = 0; i < x.size(); i++) {
        // add reference pose info
        geometry_msgs::msg::PoseStamped pose;
        pose.pose.position.x = x[i];
        pose.pose.position.y = y[i];
        pose.pose.position.z = 0.0;
        reference_waypoint.poses.push_back(pose);
        reference_path.poses.push_back(pose);

        // add reference velocity info
        geometry_msgs::msg::TwistStamped twist;
        float scaled_v = ref_v_scale_ * v[i];
        scaled_v = std::clamp(scaled_v, scaled_v_min_, scaled_v_max_);
        twist.twist.linear.x = scaled_v;  // 스케일링된 속도 사용 (원본 v[i] 대신)
        twist.twist.linear.y = 0.0;
        twist.twist.linear.z = 0.0;
        reference_waypoint.twists.push_back(twist);

        // add line
        int skip_num = 3;
        if (i > 0 && i % skip_num == 1) {  // skip the first point && i % skip_num == 1)

            // decide marker color
            std_msgs::msg::ColorRGBA current_marker_color;

            // simple normalization of the current velocity
            double normalized_v = (v[i] - ref_v_min) / std::max((ref_v_max - ref_v_min), 0.1);  // 0 <= normalized_v <= 1
            tinycolormap::Color colormap_val = tinycolormap::GetColor(normalized_v, tinycolormap::ColormapType::Heat);

            current_marker_color.r = colormap_val.r();
            current_marker_color.g = colormap_val.g();
            current_marker_color.b = colormap_val.b();
            current_marker_color.a = 1.0;

            // set 2 positions to draw line
            visualization_msgs::msg::Marker current_marker = marker_template;
            current_marker.id = marker_id;  // set an unique id
            current_marker.points.push_back(prev_marker_point);
            current_marker.colors.push_back(current_marker_color);
            geometry_msgs::msg::Point current_marker_point;
            current_marker_point.x = x[i];
            current_marker_point.y = y[i];
            current_marker_point.z = 0.0;
            prev_marker_point = current_marker_point;
            current_marker.points.push_back(current_marker_point);
            current_marker.colors.push_back(current_marker_color);

            // add current marker to markers
            polygon_markers.markers.push_back(current_marker);
            marker_id++;
        }
    }

    // publish waypoint msg
    reference_waypoint_pub_ = this->create_publisher<waypoint_msgs::msg::Waypoint>(topic_name_waypoint_, rclcpp::QoS(1).transient_local());
    reference_waypoint_pub_->publish(reference_waypoint);

    // publish path msg
    reference_path_pub_ = this->create_publisher<nav_msgs::msg::Path>(topic_name_path_, rclcpp::QoS(1).transient_local());
    reference_path_pub_->publish(reference_path);

    // publish visualization msg
    reference_rvizmarker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(topic_name_rviz_waypoint_marker_, rclcpp::QoS(1).transient_local());
    reference_rvizmarker_pub_->publish(polygon_markers);
}

}  // namespace planning