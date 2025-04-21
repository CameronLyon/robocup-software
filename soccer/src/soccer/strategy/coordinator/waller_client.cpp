#pragma once

#include "waller_client.hpp"

#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <spdlog/spdlog.h>

#include <rj_msgs/msg/waller_coordinator.hpp>
#include <rj_msgs/srv/waller_coordinator.hpp>

#include "waller_coordinator.hpp"

namespace strategy {

/**
 * @brief Client for interacting with the Waller coordinator.
 *
 * Manages membership in the waller group and tracks the list of wallers.
 */

WallerClient::WallerClient(rclcpp::Node::SharedPtr node, uint8_t robot_id)
    : node_{std::move(node)}, robot_id_{robot_id} {
    client_ = node->create_client<rj_msgs::srv::WallerCoordinator>("waller_coordinator_srv");
}

void WallerClient::join_group(StatusCallback callback) {
    if (am_i_member_) {
        return;
    }

    if (!client_->wait_for_service(std::chrono::seconds(1))) {
        SPDLOG_ERROR("Waller service not available.");
        if (callback) {
            callback(Result{false});
        }
        return;
    }

    auto request = std::make_shared<rj_msgs::srv::WallerCoordinator::Request>();
    request->robot_id = robot_id_;
    request->wants_to_wall = true;

    client_->async_send_request(
        request, [this, callback = std::move(callback)](
                     rclcpp::Client<rj_msgs::srv::WallerCoordinator>::SharedFuture
                         future) {  // 6 NOLINT(performance-unnecessary-value-param) --
                                    //  ROS2 async callbacks require value capture.
            if (!future.valid() || !future.get()->success) {
                if (callback) {
                    callback(Result{false});
                }
                return;
            }

            am_i_member_ = true;

            subscription_ = node_->create_subscription<rj_msgs::msg::WallerCoordinator>(
                "waller_coordinator_data", rclcpp::QoS(1).transient_local(),
                [this, callback = std::move(callback)] (const rj_msgs::msg::WallerCoordinator::SharedPtr msg) {
                    walling_robots_ = msg->walling_robots;
                    if (callback) {
                        callback(Result{true, walling_robots_});
                    }
                });
    });
}

void WallerClient::leave_group(StatusCallback callback) {
    if (!am_i_member_) {
        if (callback) {
            callback(Result{false});
        }
        return;
    }

    auto request = std::make_shared<rj_msgs::srv::WallerCoordinator::Request>();
    request->robot_id = robot_id_;
    request->wants_to_wall = false;

    client_->async_send_request(
        request, [this, callback = std::move(callback)](
                     rclcpp::Client<rj_msgs::srv::WallerCoordinator>::SharedFuture
                         future) {  // 6 NOLINT(performance-unnecessary-value-param) --
                                    //  ROS2 async callbacks require value capture.
            if (!future.valid() || !future.get()->success) {
                if (callback) {
                    callback(Result{false});
                }
                return;
            }

            am_i_member_ = false;

            subscription_.reset();
            walling_robots_.clear();

            if (callback) {
                callback(Result{false});
            }
    });
}

bool WallerClient::am_i_member() const { return am_i_member_; }

std::vector<uint8_t> WallerClient::walling_robots() const { return walling_robots_; }

}  // namespace strategy
