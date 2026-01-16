#include "reference_sdf_generator/reference_sdf_generator.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<reference_sdf_generator::ReferenceSDFGenerator>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
};
