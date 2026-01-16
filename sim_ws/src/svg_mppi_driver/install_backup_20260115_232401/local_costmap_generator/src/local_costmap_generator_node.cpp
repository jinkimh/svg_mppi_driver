#include "local_costmap_generator/local_costmap_generator.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<local_costmap_generator::LocalCostmapGenerator>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
};
