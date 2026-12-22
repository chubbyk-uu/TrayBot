#include "tb/twist.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <unistd.h>

int main(int argc, char **argv) {
    using namespace traybot::twist;
    using Twist = geometry_msgs::msg::Twist;
    using namespace std::chrono_literals;
    if (isatty(STDOUT_FILENO))
        return 2;
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("traybot_keyboard_bridge");
    Keyboard keys;
    auto subscription =
        node->create_subscription<Twist>("/traybot/cmd_vel", rclcpp::QoS(1), [&](const Twist &t) {
            keys.receive(t.linear.x, t.angular.z, now());
        });
    auto timer = node->create_wall_timer(10ms, [&] {
        if (subscription->get_publisher_count() != 1)
            keys.last = {};
        if (write(STDOUT_FILENO, &keys.last, sizeof(Packet)) != sizeof(Packet))
            rclcpp::shutdown();
    });
    rclcpp::spin(node);
    if (rclcpp::ok())
        rclcpp::shutdown();
}
