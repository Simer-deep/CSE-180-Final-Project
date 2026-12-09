#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <memory>

#include "person_localizer.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("depth_tracker");
    auto buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tf2_ros::TransformListener listener(*buffer);
    PersonLocalizer localizer(node, buffer);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
