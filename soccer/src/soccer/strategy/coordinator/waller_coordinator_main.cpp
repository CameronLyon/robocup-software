#include <rclcpp/rclcpp.hpp>

#include "waller_coordinator.hpp"

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<strategy::WallerCoordinator>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
