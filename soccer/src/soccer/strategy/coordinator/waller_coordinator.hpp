#pragma once

#include <set>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <rj_msgs/msg/waller_coordinator.hpp>
#include <rj_msgs/srv/waller_coordinator.hpp>

#include "coordinator.hpp"
#include "rj_constants/constants.hpp"

namespace strategy {

class WallerCoordinator
    : public Coordinator<WallerCoordinator, rj_msgs::srv::WallerCoordinator, rj_msgs::msg::WallerCoordinator> {

public:
    WallerCoordinator();
    ~WallerCoordinator() override = default;
    WallerCoordinator(const WallerCoordinator&) = delete;
    WallerCoordinator& operator=(const WallerCoordinator&) = delete;
    WallerCoordinator(WallerCoordinator&&) = delete;
    WallerCoordinator& operator=(WallerCoordinator&&) = delete;

    void service_callback(RequestPtr request, ResponsePtr response);

private:
    void publish_wallers();

    std::set<uint8_t> walling_robots_{};
    std::vector<uint8_t> last_waller_positions_{};  // Zero-initialized

    static constexpr int kMaxWallSize = 5;

};

}  // namespace strategy