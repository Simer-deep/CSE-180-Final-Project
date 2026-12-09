#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <navigation/navigation.hpp>
#include "person_localizer.hpp"
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/action/spin.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>
#include <tf2/time.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <future>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

struct SeenPerson
{
    double x;
    double y;
    int observations;
};

bool isClearWaypoint(const nav_msgs::msg::OccupancyGrid &map, double x, double y)
{
    double resolution = map.info.resolution;
    int col = static_cast<int>(std::floor((x - map.info.origin.position.x) / resolution));
    int row = static_cast<int>(std::floor((y - map.info.origin.position.y) / resolution));
    int margin = static_cast<int>(std::ceil(0.35 / resolution));

    for (int dy = -margin; dy <= margin; ++dy)
    {
        for (int dx = -margin; dx <= margin; ++dx)
        {
            if (dx * dx + dy * dy > margin * margin)
                continue;

            int cx = col + dx;
            int cy = row + dy;

            if (cx < 0 || cy < 0 ||
                cx >= static_cast<int>(map.info.width) ||
                cy >= static_cast<int>(map.info.height))
                return false;

            int cell = map.data[cy * map.info.width + cx];
            if (cell < 0 || cell >= 50)
                return false;
        }
    }

    return true;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("warehouse_route");
    auto tf_buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tf2_ros::TransformListener tf_listener(*tf_buffer);

    std::vector<double> default_route = {
         0.0, -18.0,
         0.0, -7.0,
        -6.0, -4.0,
        -6.0, -16.0,
       -12.0, -19.0,
       -12.0, -7.0,
        -6.0,  3.0,
        -12.0, 13.0,
         0.0, 20.0,
         0.0,  7.0,
         9.0, 12.0,
        12.0, 20.0,
        12.0, 12.0,
         9.0, -4.0,
         5.0, -1.0,
         9.0, -16.0,
        13.0, -19.0,
        13.0, -7.0
    };

    auto route = node->declare_parameter<std::vector<double>>("waypoints", default_route);
    int max_waypoints = node->declare_parameter<int>("max_waypoints", 0);
    int navigation_timeout = node->declare_parameter<int>("navigation_timeout", 600);
    int spin_timeout = node->declare_parameter<int>("spin_timeout", 45);
    bool dry_run = node->declare_parameter<bool>("dry_run", false);
    bool spin_at_waypoints = node->declare_parameter<bool>("spin_at_waypoints", true);
    bool integrated_tracking = node->declare_parameter<bool>("integrated_tracking", true);
    int perception_check_seconds = node->declare_parameter<int>("perception_check_seconds", 0);

    // The autonomous search owns the RGB-D, camera-info and detection subscriptions.
    // For standalone navigation tests, disable integrated tracking if a separate
    // depth_tracker process is already running.
    std::unique_ptr<PersonLocalizer> localizer;
    if (integrated_tracking)
        localizer = std::make_unique<PersonLocalizer>(node, tf_buffer);

    nav_msgs::msg::OccupancyGrid::SharedPtr warehouse_map;
    auto map_sub = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", rclcpp::QoS(1).reliable().transient_local(),
        [&](nav_msgs::msg::OccupancyGrid::SharedPtr msg)
        {
            warehouse_map = msg;
        });

    auto marker_pub = node->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/search_markers", rclcpp::QoS(1).reliable().transient_local());

    std::map<int, SeenPerson> people;
    auto refresh_people = [&]()
    {
        if (!localizer)
            return;
        people.clear();
        for (const auto &track : localizer->confirmedSnapshot())
            people[track.id] = {track.x, track.y, track.count};
    };
    std::vector<std::pair<double, double>> waypoints;
    std::vector<bool> visited;
    geometry_msgs::msg::Pose home;
    bool have_home = false;

    auto publish_markers = [&]()
    {
        refresh_people();
        visualization_msgs::msg::MarkerArray output;
        visualization_msgs::msg::Marker clear;
        clear.action = visualization_msgs::msg::Marker::DELETEALL;
        output.markers.push_back(clear);

        if (have_home)
        {
            visualization_msgs::msg::Marker start;
            start.header.frame_id = "map";
            start.header.stamp = node->now();
            start.ns = "home";
            start.id = 0;
            start.type = visualization_msgs::msg::Marker::CYLINDER;
            start.action = visualization_msgs::msg::Marker::ADD;
            start.pose = home;
            start.scale.x = 0.7;
            start.scale.y = 0.7;
            start.scale.z = 0.08;
            start.color.r = 0.1;
            start.color.g = 0.9;
            start.color.b = 0.2;
            start.color.a = 0.9;
            output.markers.push_back(start);
        }

        for (std::size_t i = 0; i < waypoints.size(); ++i)
        {
            visualization_msgs::msg::Marker point;
            point.header.frame_id = "map";
            point.header.stamp = node->now();
            point.ns = "waypoints";
            point.id = static_cast<int>(i);
            point.type = visualization_msgs::msg::Marker::SPHERE;
            point.action = visualization_msgs::msg::Marker::ADD;
            point.pose.position.x = waypoints[i].first;
            point.pose.position.y = waypoints[i].second;
            point.pose.position.z = 0.15;
            point.pose.orientation.w = 1.0;
            point.scale.x = 0.35;
            point.scale.y = 0.35;
            point.scale.z = 0.35;
            point.color.r = visited[i] ? 0.1 : 0.2;
            point.color.g = visited[i] ? 0.9 : 0.6;
            point.color.b = visited[i] ? 0.2 : 1.0;
            point.color.a = 0.85;
            output.markers.push_back(point);
        }

        for (const auto &entry : people)
        {
            if (entry.second.observations < 2)
                continue;

            visualization_msgs::msg::Marker point;
            point.header.frame_id = "map";
            point.header.stamp = node->now();
            point.ns = "people";
            point.id = entry.first;
            point.type = visualization_msgs::msg::Marker::CYLINDER;
            point.action = visualization_msgs::msg::Marker::ADD;
            point.pose.position.x = entry.second.x;
            point.pose.position.y = entry.second.y;
            point.pose.position.z = 0.45;
            point.pose.orientation.w = 1.0;
            point.scale.x = 0.6;
            point.scale.y = 0.6;
            point.scale.z = 0.9;
            point.color.r = 1.0;
            point.color.g = 0.2;
            point.color.b = 0.1;
            point.color.a = 0.8;
            output.markers.push_back(point);

            visualization_msgs::msg::Marker label = point;
            label.ns = "person_labels";
            label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            label.pose.position.z = 1.25;
            label.scale.z = 0.45;
            label.color.r = 1.0;
            label.color.g = 1.0;
            label.color.b = 1.0;
            label.color.a = 1.0;
            label.text = "Person " + std::to_string(entry.first) +
                         " (" + std::to_string(entry.second.observations) + " sightings)";
            output.markers.push_back(label);
        }

        marker_pub->publish(output);
    };

    auto report_people = [&]()
    {
        refresh_people();
        int confirmed = 0;
        for (const auto &entry : people)
        {
            if (entry.second.observations < 2)
                continue;
            RCLCPP_INFO(node->get_logger(),
                        "Person %d: x=%.2f, y=%.2f, observations=%d",
                        entry.first, entry.second.x, entry.second.y,
                        entry.second.observations);
            ++confirmed;
        }
        return confirmed;
    };

    auto track_sub = node->create_subscription<visualization_msgs::msg::MarkerArray>(
        "/person_tracks", 10,
        [&](visualization_msgs::msg::MarkerArray::SharedPtr msg)
        {
            // In integrated mode, the localizer owns the authoritative tracks.
            if (localizer)
            {
                publish_markers();
                return;
            }
            for (const auto &marker : msg->markers)
            {
                if (marker.action == visualization_msgs::msg::Marker::DELETEALL)
                {
                    people.clear();
                    continue;
                }

                if (marker.ns != "person_track")
                    continue;

                if (marker.action == visualization_msgs::msg::Marker::DELETE)
                {
                    people.erase(marker.id);
                    continue;
                }

                if (marker.action != visualization_msgs::msg::Marker::ADD ||
                    marker.header.frame_id != "map")
                    continue;

                int observations = 0;
                try
                {
                    observations = std::stoi(marker.text);
                }
                catch (const std::exception &)
                {
                    continue;
                }

                people[marker.id] = {
                    marker.pose.position.x,
                    marker.pose.position.y,
                    observations
                };
            }

            publish_markers();
        });

    RCLCPP_INFO(node->get_logger(), "Waiting for the warehouse map and robot position");

    auto started = std::chrono::steady_clock::now();
    while (rclcpp::ok() && (!warehouse_map || !have_home))
    {
        rclcpp::spin_some(node);

        if (!have_home)
        {
            try
            {
                auto transform = tf_buffer->lookupTransform(
                    "map", "base_link", tf2::TimePointZero);
                home.position.x = transform.transform.translation.x;
                home.position.y = transform.transform.translation.y;
                home.position.z = transform.transform.translation.z;
                home.orientation = transform.transform.rotation;
                have_home = true;
            }
            catch (const tf2::TransformException &)
            {
            }
        }

        if (std::chrono::steady_clock::now() - started > std::chrono::seconds(30))
            break;

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    if (!warehouse_map || !have_home)
    {
        RCLCPP_ERROR(node->get_logger(), "Map or robot position is unavailable");
        rclcpp::shutdown();
        return 1;
    }

    RCLCPP_INFO(node->get_logger(), "Robot start: x=%.2f, y=%.2f",
                home.position.x, home.position.y);
    RCLCPP_INFO(node->get_logger(), "Map: %u x %u at %.3f m/cell",
                warehouse_map->info.width, warehouse_map->info.height,
                warehouse_map->info.resolution);

    if (route.size() % 2 != 0)
    {
        RCLCPP_ERROR(node->get_logger(), "Waypoints must be x,y coordinate pairs");
        rclcpp::shutdown();
        return 1;
    }

    for (std::size_t i = 0; i < route.size(); i += 2)
    {
        double x = route[i];
        double y = route[i + 1];

        if (!isClearWaypoint(*warehouse_map, x, y))
        {
            RCLCPP_WARN(node->get_logger(),
                        "Skipping blocked waypoint (%.2f, %.2f)", x, y);
            continue;
        }

        waypoints.emplace_back(x, y);
    }

    if (max_waypoints > 0 &&
        static_cast<std::size_t>(max_waypoints) < waypoints.size())
        waypoints.resize(max_waypoints);

    visited.resize(waypoints.size(), false);
    RCLCPP_INFO(node->get_logger(), "Ready with %zu waypoints", waypoints.size());
    publish_markers();

    if (waypoints.empty())
    {
        RCLCPP_ERROR(node->get_logger(), "No safe waypoints available");
        rclcpp::shutdown();
        return 1;
    }

    if (dry_run)
    {
        for (std::size_t i = 0; i < waypoints.size(); ++i)
            RCLCPP_INFO(node->get_logger(), "Waypoint %zu: (%.2f, %.2f)",
                        i + 1, waypoints[i].first, waypoints[i].second);

        RCLCPP_INFO(node->get_logger(), "Dry run complete. Robot did not move.");
        rclcpp::shutdown();
        return 0;
    }

    auto observe_for = [&](int seconds)
    {
        auto until = std::chrono::steady_clock::now() + std::chrono::seconds(seconds);
        while (rclcpp::ok() && std::chrono::steady_clock::now() < until)
        {
            rclcpp::spin_some(node);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    };

    if (perception_check_seconds > 0)
    {
        RCLCPP_INFO(node->get_logger(),
                    "Stationary perception check for %d seconds; robot will not move",
                    perception_check_seconds);
        observe_for(perception_check_seconds);
        if (localizer)
            localizer->stop();
        publish_markers();
        int confirmed = report_people();
        RCLCPP_INFO(node->get_logger(),
                    "Perception check finished. Confirmed people: %d. Robot did not move.",
                    confirmed);
        rclcpp::shutdown();
        return 0;
    }

    // Give the integrated sensor pipeline a brief opportunity to establish
    // depth history, timestamped TF and initial detections before moving.
    if (localizer)
        observe_for(2);

    auto move_client = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
        node, "navigate_to_pose");

    if (!move_client->wait_for_action_server(std::chrono::seconds(20)))
    {
        RCLCPP_ERROR(node->get_logger(), "Nav2 navigation is not available");
        rclcpp::shutdown();
        return 1;
    }

    auto spin_client = rclcpp_action::create_client<nav2_msgs::action::Spin>(node, "spin");
    if (spin_at_waypoints &&
        !spin_client->wait_for_action_server(std::chrono::seconds(10)))
    {
        RCLCPP_WARN(node->get_logger(), "Spin is unavailable; skipping rotations");
        spin_at_waypoints = false;
    }

    auto run_action = [&](auto client, const auto &goal, int timeout, const char *name)
    {
        auto goal_future = client->async_send_goal(goal);
        if (rclcpp::spin_until_future_complete(
                node, goal_future, std::chrono::seconds(10)) !=
            rclcpp::FutureReturnCode::SUCCESS)
        {
            RCLCPP_WARN(node->get_logger(), "%s: no goal response", name);
            return false;
        }

        auto goal_handle = goal_future.get();
        if (!goal_handle)
        {
            RCLCPP_WARN(node->get_logger(), "%s: goal rejected", name);
            return false;
        }

        RCLCPP_INFO(node->get_logger(), "%s: goal accepted", name);
        auto result_future = client->async_get_result(goal_handle);
        auto begun = std::chrono::steady_clock::now();

        while (rclcpp::ok())
        {
            rclcpp::spin_some(node);

            if (result_future.wait_for(std::chrono::milliseconds(0)) ==
                std::future_status::ready)
            {
                auto result = result_future.get();
                bool success = result.code == rclcpp_action::ResultCode::SUCCEEDED;
                RCLCPP_INFO(node->get_logger(), "%s: %s (result %d, elapsed %.1f s)",
                            name, success ? "succeeded" : "failed",
                            static_cast<int>(result.code),
                            std::chrono::duration<double>(
                                std::chrono::steady_clock::now() - begun).count());
                return success;
            }

            if (std::chrono::steady_clock::now() - begun >
                std::chrono::seconds(timeout))
            {
                RCLCPP_WARN(node->get_logger(),
                            "%s: timed out after %.1f s (limit %d s); canceling goal",
                            name, std::chrono::duration<double>(
                                std::chrono::steady_clock::now() - begun).count(),
                            timeout);
                auto cancel_future = client->async_cancel_goal(goal_handle);
                rclcpp::spin_until_future_complete(
                    node, cancel_future, std::chrono::seconds(3));
                return false;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        client->async_cancel_goal(goal_handle);
        return false;
    };


    // Use the provided MRTP Navigator for goal submission and completion.
    // Keep the tested direct clients as fallbacks for the Navigator wrapper's
    // acceptance-status race (a goal may already be executing at response time).
    auto navigator = std::make_shared<Navigator>();
    if (navigator->has_parameter("use_sim_time"))
        navigator->set_parameter(rclcpp::Parameter("use_sim_time", true));
    else
        navigator->declare_parameter<bool>("use_sim_time", true);
    rclcpp::spin_some(navigator);

    auto wait_mrtp = [&](int timeout, const char *name)
    {
        auto begun = std::chrono::steady_clock::now();
        while (rclcpp::ok())
        {
            rclcpp::spin_some(node);
            if (navigator->IsTaskComplete())
            {
                auto status = navigator->GetResult();
                bool succeeded = status == rclcpp_action::ResultCode::SUCCEEDED;
                RCLCPP_INFO(node->get_logger(),
                            "%s: %s using MRTP Navigator (result %d, elapsed %.1f s)",
                            name, succeeded ? "succeeded" : "failed",
                            static_cast<int>(status),
                            std::chrono::duration<double>(
                                std::chrono::steady_clock::now() - begun).count());
                return succeeded;
            }

            if (std::chrono::steady_clock::now() - begun >
                std::chrono::seconds(timeout))
            {
                RCLCPP_WARN(node->get_logger(),
                            "%s: MRTP Navigator timed out after %.1f s; canceling",
                            name, std::chrono::duration<double>(
                                std::chrono::steady_clock::now() - begun).count());
                navigator->CancelTask();
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        navigator->CancelTask();
        return false;
    };

    auto navigate = [&](const nav2_msgs::action::NavigateToPose::Goal &goal,
                        int timeout, const char *name)
    {
        auto pose = std::make_shared<geometry_msgs::msg::Pose>(goal.pose.pose);
        if (navigator->GoToPose(pose))
            return wait_mrtp(timeout, name);

        RCLCPP_WARN(node->get_logger(),
                    "%s: MRTP Navigator did not report acceptance; retrying via Nav2 action",
                    name);
        return run_action(move_client, goal, timeout, name);
    };

    auto rotate = [&](const nav2_msgs::action::Spin::Goal &goal,
                      int timeout, const char *name)
    {
        if (navigator->Spin(goal.target_yaw))
            return wait_mrtp(timeout, name);

        RCLCPP_WARN(node->get_logger(),
                    "%s: MRTP Navigator did not report acceptance; retrying via Nav2 action",
                    name);
        return run_action(spin_client, goal, timeout, name);
    };

    double last_x = home.position.x;
    double last_y = home.position.y;
    int failed = 0;

    for (std::size_t i = 0; i < waypoints.size() && rclcpp::ok(); ++i)
    {
        double x = waypoints[i].first;
        double y = waypoints[i].second;
        double angle = std::atan2(y - last_y, x - last_x);

        nav2_msgs::action::NavigateToPose::Goal goal;
        goal.pose.header.frame_id = "map";
        goal.pose.header.stamp = node->now();
        goal.pose.pose.position.x = x;
        goal.pose.pose.position.y = y;
        goal.pose.pose.orientation.z = std::sin(angle / 2.0);
        goal.pose.pose.orientation.w = std::cos(angle / 2.0);

        RCLCPP_INFO(node->get_logger(), "Waypoint %zu/%zu: (%.2f, %.2f)",
                    i + 1, waypoints.size(), x, y);

        if (!navigate(goal, navigation_timeout, "Navigate"))
        {
            RCLCPP_WARN(node->get_logger(), "Could not reach waypoint %zu", i + 1);
            ++failed;
            continue;
        }

        last_x = x;
        last_y = y;
        visited[i] = true;
        publish_markers();

        if (spin_at_waypoints)
        {
            for (int turn = 0; turn < 2; ++turn)
            {
                nav2_msgs::action::Spin::Goal spin_goal;
                spin_goal.target_yaw = 3.14159;
                if (!rotate(spin_goal, spin_timeout, "Spin"))
                {
                    RCLCPP_WARN(node->get_logger(),
                                "Rotation failed at waypoint %zu", i + 1);
                    break;
                }
            }
        }
    }

    if (rclcpp::ok())
    {
        RCLCPP_INFO(node->get_logger(), "Returning to the starting position");

        nav2_msgs::action::NavigateToPose::Goal goal;
        goal.pose.header.frame_id = "map";
        goal.pose.header.stamp = node->now();
        goal.pose.pose = home;
        if (!navigate(goal, navigation_timeout, "Return home"))
        {
            RCLCPP_ERROR(node->get_logger(), "Could not return to the starting position");
            ++failed;
        }
    }

    if (localizer && rclcpp::ok())
        observe_for(2);
    if (localizer)
        localizer->stop();
    rclcpp::spin_some(node);
    publish_markers();
    int confirmed = report_people();

    RCLCPP_INFO(node->get_logger(),
                "Search finished. Confirmed people: %d. Navigation failures: %d",
                confirmed, failed);

    rclcpp::shutdown();
    return failed == 0 ? 0 : 1;
}
