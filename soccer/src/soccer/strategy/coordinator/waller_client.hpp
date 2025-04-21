#pragma once

#include <functional>

#include <rclcpp/rclcpp.hpp>

#include <rj_msgs/msg/waller_coordinator.hpp>
#include <rj_msgs/srv/waller_coordinator.hpp>

namespace strategy {

/**
 * @brief Client for interacting with the Waller coordinator.
 *
 * Manages membership in the waller group and tracks the list of wallers.
 */
class WallerClient {
public:
    struct Result {
        bool am_i_member{false};  // Whether this robot is currently a member of the waller group.
        std::optional<std::vector<uint8_t>> walling_robots{};  // List of walling robots
    };

    using StatusCallback = std::function<void(Result)>;

    explicit WallerClient(rclcpp::Node::SharedPtr node, uint8_t robot_id);
    ~WallerClient() = default;
    WallerClient(const WallerClient&) = delete;
    WallerClient& operator=(const WallerClient&) = delete;
    WallerClient(WallerClient&&) = delete;
    WallerClient& operator=(WallerClient&&) = delete;

    /**
     * @brief Join the waller group.
     * @param callback Called with current membership status after attempt to join.
     */
    void join_group(StatusCallback callback = nullptr);

    /**
     * @brief Leave the waller group.
     * @param callback Called with current membership status after attempt to leave.
     */
    void leave_group(StatusCallback callback = nullptr);

    /**
     * @brief Check if this robot is a member of the waller group.
     */
    [[nodiscard]] bool am_i_member() const;

    /**
     * @brief Get the list of wallers.
     */
    [[nodiscard]] std::vector<uint8_t> walling_robots() const;

private:
    rclcpp::Node::SharedPtr node_;
    const uint8_t robot_id_;  // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members) -- class
                              // isn't move/copy-able anyway
    rclcpp::Client<rj_msgs::srv::WallerCoordinator>::SharedPtr client_;
    rclcpp::Subscription<rj_msgs::msg::WallerCoordinator>::SharedPtr subscription_;

    bool am_i_member_{false};
    std::vector<uint8_t> walling_robots_{};
};

}  // namespace strategy
