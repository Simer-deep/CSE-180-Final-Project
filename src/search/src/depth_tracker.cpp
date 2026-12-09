#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <vector>

struct PersonTrack
{
    int id;
    double x;
    double y;
    int count;
    rclcpp::Time last_seen;
};

double readDepth(const sensor_msgs::msg::Image &image, int x, int y)
{
    if (x < 0 || y < 0 ||
        x >= static_cast<int>(image.width) ||
        y >= static_cast<int>(image.height))
        return 0.0;

    if (image.encoding != "32FC1" && image.encoding != "16UC1")
        return 0.0;

    int bytes = image.encoding == "32FC1" ? 4 : 2;
    std::size_t offset = static_cast<std::size_t>(y) * image.step +
                         static_cast<std::size_t>(x) * bytes;

    if (offset + bytes > image.data.size())
        return 0.0;

    uint8_t raw[4] = {};
    bool machine_big_endian = []()
    {
        const uint16_t one = 1;
        return reinterpret_cast<const uint8_t *>(&one)[0] == 0;
    }();

    for (int i = 0; i < bytes; ++i)
    {
        int index = image.is_bigendian == machine_big_endian ? i : bytes - 1 - i;
        raw[i] = image.data[offset + index];
    }

    if (bytes == 2)
    {
        uint16_t millimeters = 0;
        std::memcpy(&millimeters, raw, 2);
        return millimeters / 1000.0;
    }

    float meters = 0.0f;
    std::memcpy(&meters, raw, 4);
    return meters;
}

double medianDepth(const sensor_msgs::msg::Image &image,
                   double cx, double cy, double width, double height,
                   double minimum, double maximum)
{
    std::vector<double> samples;
    int left = static_cast<int>(std::floor(cx - width * 0.15));
    int right = static_cast<int>(std::ceil(cx + width * 0.15));
    int top = static_cast<int>(std::floor(cy - height * 0.15));
    int bottom = static_cast<int>(std::ceil(cy + height * 0.15));

    for (int y = top; y <= bottom; y += 3)
    {
        for (int x = left; x <= right; x += 3)
        {
            double meters = readDepth(image, x, y);
            if (std::isfinite(meters) && meters >= minimum && meters <= maximum)
                samples.push_back(meters);
        }
    }

    if (samples.size() < 4)
        return 0.0;

    std::sort(samples.begin(), samples.end());
    return samples[samples.size() / 2];
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("depth_tracker");
    auto tf_buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tf2_ros::TransformListener tf_listener(*tf_buffer);

    std::string depth_topic = node->declare_parameter<std::string>(
        "depth_topic", "/rgbd_camera/depth_image");
    std::string info_topic = node->declare_parameter<std::string>(
        "camera_info_topic", "/rgbd_camera/camera_info");
    std::string detections_topic = node->declare_parameter<std::string>(
        "detections_topic", "/person_detections");
    double min_depth = node->declare_parameter<double>("min_depth", 0.4);
    double max_depth = node->declare_parameter<double>("max_depth", 8.0);
    double depth_tolerance = node->declare_parameter<double>("depth_tolerance", 0.15);
    double merge_distance = node->declare_parameter<double>("merge_distance", 0.9);

    sensor_msgs::msg::CameraInfo::SharedPtr camera_info;
    std::deque<sensor_msgs::msg::Image::SharedPtr> depth_images;
    std::vector<PersonTrack> tracks;
    int next_track_id = 1;

    auto tracks_pub = node->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/person_tracks", rclcpp::QoS(1).reliable().transient_local());

    auto info_sub = node->create_subscription<sensor_msgs::msg::CameraInfo>(
        info_topic, rclcpp::SensorDataQoS(),
        [&](sensor_msgs::msg::CameraInfo::SharedPtr msg)
        {
            if (msg->k[0] > 0 && msg->k[4] > 0)
                camera_info = msg;
        });

    auto depth_sub = node->create_subscription<sensor_msgs::msg::Image>(
        depth_topic, rclcpp::SensorDataQoS(),
        [&](sensor_msgs::msg::Image::SharedPtr msg)
        {
            depth_images.push_back(msg);
            while (depth_images.size() > 60)
                depth_images.pop_front();
        });

    auto detections_sub = node->create_subscription<vision_msgs::msg::Detection2DArray>(
        detections_topic, 10,
        [&](vision_msgs::msg::Detection2DArray::SharedPtr msg)
        {
            if (!camera_info || depth_images.empty())
                return;

            rclcpp::Time time(msg->header.stamp);
            sensor_msgs::msg::Image::SharedPtr depth;
            double closest_gap = depth_tolerance;

            for (const auto &candidate : depth_images)
            {
                double difference = std::abs(
                    (rclcpp::Time(candidate->header.stamp) - time).seconds());

                if (difference <= closest_gap)
                {
                    closest_gap = difference;
                    depth = candidate;
                }
            }

            if (!depth)
            {
                RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                                     "Waiting for depth images matching RGB timestamps");
                return;
            }

            double fx = camera_info->k[0];
            double fy = camera_info->k[4];
            double px = camera_info->k[2];
            double py = camera_info->k[5];
            double scale_x = static_cast<double>(depth->width) / camera_info->width;
            double scale_y = static_cast<double>(depth->height) / camera_info->height;

            for (const auto &detection : msg->detections)
            {
                bool person = false;
                for (const auto &result : detection.results)
                {
                    if ((result.hypothesis.class_id == "person" ||
                         result.hypothesis.class_id == "0") &&
                        result.hypothesis.score >= 0.4)
                        person = true;
                }

                if (!person)
                    continue;

                double cx = detection.bbox.center.position.x;
                double cy = detection.bbox.center.position.y;
                double width = detection.bbox.size_x;
                double height = detection.bbox.size_y;

                if (width < 2 || height < 2 || fx <= 0 || fy <= 0)
                    continue;

                double meters = medianDepth(
                    *depth, cx * scale_x, cy * scale_y,
                    width * scale_x, height * scale_y,
                    min_depth, max_depth);

                if (meters == 0.0)
                    continue;

                geometry_msgs::msg::PointStamped camera_point;
                camera_point.header = depth->header;
                camera_point.header.stamp = msg->header.stamp;
                camera_point.point.x = (cx - px) * meters / fx;
                camera_point.point.y = (cy - py) * meters / fy;
                camera_point.point.z = meters;

                try
                {
                    auto transform = tf_buffer->lookupTransform(
                        "map", camera_point.header.frame_id, time,
                        rclcpp::Duration::from_seconds(0.05));

                    geometry_msgs::msg::PointStamped map_point;
                    tf2::doTransform(camera_point, map_point, transform);

                    double x = map_point.point.x;
                    double y = map_point.point.y;
                    int closest = -1;
                    double nearest = merge_distance;

                    for (std::size_t i = 0; i < tracks.size(); ++i)
                    {
                        double distance = std::hypot(x - tracks[i].x,
                                                     y - tracks[i].y);
                        if (distance < nearest)
                        {
                            nearest = distance;
                            closest = static_cast<int>(i);
                        }
                    }

                    if (closest < 0)
                    {
                        tracks.push_back({next_track_id++, x, y, 1, time});
                    }
                    else if (tracks[closest].last_seen != time)
                    {
                        auto &track = tracks[closest];
                        track.x = (track.x * track.count + x) / (track.count + 1);
                        track.y = (track.y * track.count + y) / (track.count + 1);
                        ++track.count;
                        track.last_seen = time;
                    }
                }
                catch (const tf2::TransformException &error)
                {
                    RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                                         "Waiting for camera-to-map TF: %s", error.what());
                }
            }

            visualization_msgs::msg::MarkerArray result;
            for (const auto &track : tracks)
            {
                visualization_msgs::msg::Marker marker;
                marker.header.frame_id = "map";
                marker.header.stamp = msg->header.stamp;
                marker.ns = "person_track";
                marker.id = track.id;
                marker.action = visualization_msgs::msg::Marker::ADD;
                marker.type = visualization_msgs::msg::Marker::SPHERE;
                marker.pose.position.x = track.x;
                marker.pose.position.y = track.y;
                marker.pose.orientation.w = 1.0;
                marker.scale.x = 0.4;
                marker.scale.y = 0.4;
                marker.scale.z = 0.4;
                marker.color.r = 1.0;
                marker.color.a = 1.0;
                marker.text = std::to_string(track.count);
                result.markers.push_back(marker);
            }

            tracks_pub->publish(result);

            int confirmed = 0;
            for (const auto &track : tracks)
                if (track.count >= 2)
                    ++confirmed;

            if (!msg->detections.empty())
                RCLCPP_INFO(node->get_logger(),
                            "Detections: %zu, tracked: %zu, confirmed: %d",
                            msg->detections.size(), tracks.size(), confirmed);
        });

    RCLCPP_INFO(node->get_logger(), "Depth tracker ready");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
