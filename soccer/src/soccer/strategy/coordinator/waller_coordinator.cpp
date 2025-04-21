#include "waller_coordinator.hpp"

#include <rj_constants/topic_names.hpp>
#include <rj_convert/ros_convert.hpp>
#include <rj_msgs/msg/waller_coordinator.hpp>

namespace strategy {

WallerCoordinator::WallerCoordinator() : Coordinator("waller_coordinator_srv", "waller_coordinator_data", "waller_coordinator_node") {}

void WallerCoordinator::service_callback(RequestPtr request, ResponsePtr response) {
    if (walling_robots_.size() == kMaxWallSize) {
        response->success = false;
        return;
    }
    
    bool membershiped_changed = request->wants_to_wall != walling_robots_.count(request->robot_id);
    
    if (membershiped_changed) {
        if (request->wants_to_wall) {
            walling_robots_.erase(request->robot_id);
        } else {
            walling_robots_.insert(request->robot_id);
        }
        publish_wallers();
    }

    response->success = true;
}

void WallerCoordinator::publish_wallers() {
    std::vector<uint8_t> waller_positions{};
    waller_positions.insert(waller_positions.begin(), walling_robots_.begin(), walling_robots_.end());

    if (waller_positions != last_waller_positions_) {
        last_waller_positions_ = waller_positions;
        publisher_->publish(rj_msgs::msg::WallerCoordinator().set__walling_robots(waller_positions));
    }
}

}  // namespace strategy
