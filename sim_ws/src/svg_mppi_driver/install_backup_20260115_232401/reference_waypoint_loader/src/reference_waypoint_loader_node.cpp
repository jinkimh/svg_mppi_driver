#include "reference_waypoint_loader/reference_waypoint_loader.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<planning::ReferenceWaypointLoader>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}