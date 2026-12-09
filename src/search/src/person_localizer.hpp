#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/exceptions.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <memory>
#include <utility>
#include <vector>
#include <string>

struct PersonTrack
{
    int id;
    double x;
    double y;
    int count;
    rclcpp::Time last_seen;
    std::deque<std::pair<double, double>> recent;
};

inline double readDepth(const sensor_msgs::msg::Image &image, int x, int y)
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
    const uint16_t one = 1;
    bool machine_big_endian = reinterpret_cast<const uint8_t *>(&one)[0] == 0;
    for (int i = 0; i < bytes; ++i)
    {
        int index = (static_cast<bool>(image.is_bigendian) == machine_big_endian)
                        ? i : bytes - 1 - i;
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

inline double medianDepth(const sensor_msgs::msg::Image &image,
                          double cx, double cy, double width, double height,
                          double minimum, double maximum)
{
    std::vector<double> samples;
    int left = static_cast<int>(std::floor(cx - width * 0.15));
    int right = static_cast<int>(std::ceil(cx + width * 0.15));
    int top = static_cast<int>(std::floor(cy - height * 0.15));
    int bottom = static_cast<int>(std::ceil(cy + height * 0.15));

    for (int y = top; y <= bottom; y += 3)
        for (int x = left; x <= right; x += 3)
        {
            double d = readDepth(image, x, y);
            if (std::isfinite(d) && d >= minimum && d <= maximum)
                samples.push_back(d);
        }

    if (samples.size() < 4)
        return 0.0;

    std::sort(samples.begin(), samples.end());
    return samples[samples.size() / 2];
}

class PersonLocalizer
{
public:
    PersonLocalizer(const std::shared_ptr<rclcpp::Node> &node,
                    const std::shared_ptr<tf2_ros::Buffer> &tf_buffer)
        : node_(node), tf_buffer_(tf_buffer)
    {
        std::string depth_topic = node_->declare_parameter<std::string>(
            "depth_topic", "/rgbd_camera/depth_image");
        std::string info_topic = node_->declare_parameter<std::string>(
            "camera_info_topic", "/rgbd_camera/camera_info");
        std::string detections_topic = node_->declare_parameter<std::string>(
            "detections_topic", "/person_detections");

        min_depth_ = node_->declare_parameter<double>("min_depth", 0.4);
        max_depth_ = node_->declare_parameter<double>("max_depth", 8.0);
        depth_tolerance_ = node_->declare_parameter<double>("depth_tolerance", 0.15);
        merge_distance_ = node_->declare_parameter<double>("merge_distance", 0.6);

        tracks_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/person_tracks", rclcpp::QoS(1).reliable().transient_local());

        info_sub_ = node_->create_subscription<sensor_msgs::msg::CameraInfo>(
            info_topic, rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::CameraInfo::SharedPtr msg)
            {
                if (msg->width > 0 && msg->height > 0 &&
                    msg->k[0] > 0 && msg->k[4] > 0)
                    camera_info_ = msg;
            });

        depth_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
            depth_topic, rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::Image::SharedPtr msg)
            {
                depth_images_.push_back(msg);
                while (depth_images_.size() > 60)
                    depth_images_.pop_front();
            });

        detections_sub_ = node_->create_subscription<vision_msgs::msg::Detection2DArray>(
            detections_topic, 10,
            [this](vision_msgs::msg::Detection2DArray::SharedPtr msg)
            {
                processDetections(*msg);
            });

        RCLCPP_INFO(node_->get_logger(),
                    "Person localizer ready: merge distance %.2f m", merge_distance_);
    }

private:
    void processDetections(const vision_msgs::msg::Detection2DArray &msg)
    {
        if (!camera_info_ || depth_images_.empty())
            return;

        rclcpp::Time time(msg.header.stamp);
        sensor_msgs::msg::Image::SharedPtr depth;
        double closest_gap = depth_tolerance_;

        for (const auto &candidate : depth_images_)
        {
            double gap = std::abs((rclcpp::Time(candidate->header.stamp) - time).seconds());
            if (gap <= closest_gap)
            {
                closest_gap = gap;
                depth = candidate;
            }
        }

        if (!depth)
        {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                                 "Waiting for depth images matching RGB timestamps");
            return;
        }

        double fx = camera_info_->k[0];
        double fy = camera_info_->k[4];
        double px = camera_info_->k[2];
        double py = camera_info_->k[5];
        double sx = static_cast<double>(depth->width) / camera_info_->width;
        double sy = static_cast<double>(depth->height) / camera_info_->height;

        for (const auto &detection : msg.detections)
        {
            bool person = false;
            for (const auto &result : detection.results)
                if ((result.hypothesis.class_id == "person" ||
                     result.hypothesis.class_id == "0") &&
                    result.hypothesis.score >= 0.4)
                    person = true;

            if (!person)
                continue;

            double u = detection.bbox.center.position.x;
            double v = detection.bbox.center.position.y;
            double width = detection.bbox.size_x;
            double height = detection.bbox.size_y;
            if (width < 2 || height < 2 || fx <= 0 || fy <= 0)
                continue;

            double d = medianDepth(*depth, u * sx, v * sy, width * sx, height * sy,
                                   min_depth_, max_depth_);
            if (d == 0.0)
                continue;

            geometry_msgs::msg::PointStamped optical_point;
            optical_point.header = depth->header;
            optical_point.header.stamp = msg.header.stamp;
            optical_point.point.x = (u - px) * d / fx;
            optical_point.point.y = (v - py) * d / fy;
            optical_point.point.z = d;

            try
            {
                auto transform = tf_buffer_->lookupTransform(
                    "map", optical_point.header.frame_id, time,
                    rclcpp::Duration::from_seconds(0.05));
                geometry_msgs::msg::PointStamped map_point;
                tf2::doTransform(optical_point, map_point, transform);

                addObservation(map_point.point.x, map_point.point.y, time);
            }
            catch (const tf2::TransformException &error)
            {
                RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                                     "Waiting for camera-to-map TF: %s", error.what());
            }
        }

        publish(msg.header.stamp);
        if (!msg.detections.empty())
        {
            int confirmed = 0;
            for (const auto &track : tracks_)
                if (track.count >= 2)
                    ++confirmed;
            RCLCPP_INFO(node_->get_logger(),
                        "Detections: %zu, tracked: %zu, confirmed: %d",
                        msg.detections.size(), tracks_.size(), confirmed);
        }
    }

    void addObservation(double x, double y, const rclcpp::Time &time)
    {
        int closest = -1;
        double nearest = merge_distance_;

        for (std::size_t i = 0; i < tracks_.size(); ++i)
        {
            const auto &track = tracks_[i];
            // One track must never absorb two detections from the same RGB frame.
            if (track.last_seen == time)
                continue;

            double dist = std::hypot(x - track.x, y - track.y);
            if (dist < nearest)
            {
                nearest = dist;
                closest = static_cast<int>(i);
            }

            // The merge rule remains M=0.6 m. Recent individual measurements
            // help associate different viewpoints when the running mean lags.
            if (dist < 0.85)
                for (const auto &sample : track.recent)
                {
                    double sample_dist = std::hypot(x - sample.first,
                                                    y - sample.second);
                    if (sample_dist < nearest)
                    {
                        nearest = sample_dist;
                        closest = static_cast<int>(i);
                    }
                }
        }

        if (closest < 0)
        {
            PersonTrack track{next_track_id_++, x, y, 1, time, {}};
            track.recent.emplace_back(x, y);
            tracks_.push_back(std::move(track));
            return;
        }

        auto &track = tracks_[closest];
        double weight = 1.0 / std::min(track.count + 1, 20);
        track.x += weight * (x - track.x);
        track.y += weight * (y - track.y);
        ++track.count;
        track.last_seen = time;
        track.recent.emplace_back(x, y);
        while (track.recent.size() > 16)
            track.recent.pop_front();
    }

    void publish(const builtin_interfaces::msg::Time &stamp)
    {
        visualization_msgs::msg::MarkerArray output;
        // Clear stale visual markers if the tracker starts fresh.
        visualization_msgs::msg::Marker clear;
        clear.action = visualization_msgs::msg::Marker::DELETEALL;
        output.markers.push_back(clear);

        for (const auto &track : tracks_)
        {
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = "map";
            marker.header.stamp = stamp;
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
            output.markers.push_back(marker);
        }
        tracks_pub_->publish(output);
    }

    std::shared_ptr<rclcpp::Node> node_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    sensor_msgs::msg::CameraInfo::SharedPtr camera_info_;
    std::deque<sensor_msgs::msg::Image::SharedPtr> depth_images_;
    std::vector<PersonTrack> tracks_;
    int next_track_id_ = 1;
    double min_depth_ = 0.4;
    double max_depth_ = 8.0;
    double depth_tolerance_ = 0.15;
    double merge_distance_ = 0.6;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr tracks_pub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detections_sub_;
};
