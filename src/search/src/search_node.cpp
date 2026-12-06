#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>
#include <tf2/time.hpp>

#include <chrono>
#include <memory>
#include <thread>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("search_node");
    auto tf_buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tf2_ros::TransformListener tf_listener(*tf_buffer);

    bool have_map = false;
    bool have_pose = false;

    auto map = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map",
        rclcpp::QoS(1).reliable().transient_local(),
        [&](nav_msgs::msg::OccupancyGrid::SharedPtr msg)
        {
            if (have_map)
                return;

            RCLCPP_INFO(node->get_logger(),
                        "Warehouse map: %u x %u cells, %.3f meters per cell",
                        msg->info.width, msg->info.height, msg->info.resolution);
            have_map = true;
        });

    RCLCPP_INFO(node->get_logger(), "Waiting for the map and robot position");

    auto started = std::chrono::steady_clock::now();
    while (rclcpp::ok() && (!have_map || !have_pose))
    {
        rclcpp::spin_some(node);

        if (!have_pose)
        {
            try
            {
                auto position = tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
                RCLCPP_INFO(node->get_logger(),
                            "Robot start: x=%.2f, y=%.2f",
                            position.transform.translation.x,
                            position.transform.translation.y);
                have_pose = true;
            }
            catch (const tf2::TransformException &)
            {
            }
        }

        if (std::chrono::steady_clock::now() - started > std::chrono::seconds(20))
            break;

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    if (!have_map)
        RCLCPP_ERROR(node->get_logger(), "No map received on /map");

    if (!have_pose)
        RCLCPP_ERROR(node->get_logger(), "No map-to-base_link transform received");

    bool ready = have_map && have_pose;
    if (ready)
        RCLCPP_INFO(node->get_logger(), "Map and starting position received");

    rclcpp::shutdown();
    return ready ? 0 : 1;
}
