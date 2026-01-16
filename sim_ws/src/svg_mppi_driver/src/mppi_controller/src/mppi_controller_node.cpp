#include "mppi_controller/mppi_controller_ros.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<mppi::MPPIControllerROS>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
};
