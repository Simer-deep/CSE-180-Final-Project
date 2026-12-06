#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include <chrono>
#include <memory>
#include <thread>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("search_node");
    bool have_map = false;
    bool have_pose = false;

    auto read_pose = [&](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
    {
        if (have_pose || msg->header.frame_id != "map")
            return;

        const auto &pose = msg->pose.pose;
        RCLCPP_INFO(node->get_logger(),
                    "Robot start: x=%.2f, y=%.2f",
                    pose.position.x, pose.position.y);
        have_pose = true;
    };

    auto amcl = node->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/amcl", 10, read_pose);

    auto amcl_pose = node->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/amcl_pose", 10, read_pose);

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

        if (std::chrono::steady_clock::now() - started > std::chrono::seconds(20))
            break;

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    if (!have_map)
        RCLCPP_ERROR(node->get_logger(), "No map received on /map");

    if (!have_pose)
        RCLCPP_ERROR(node->get_logger(), "No map-frame pose received on /amcl or /amcl_pose");

    bool ready = have_map && have_pose;
    if (ready)
        RCLCPP_INFO(node->get_logger(), "Map and starting position received");

    rclcpp::shutdown();
    return ready ? 0 : 1;
}
