#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/exceptions.h>

#include <algorithm>
#include <chrono>
#include <mutex>
#include <thread>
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
        // Require independent repeated sightings before publishing a person.
        // Three frames reject short two-frame localization outliers without
        // changing the professor's 0.6 m spatial association threshold.
        const auto requested_confirmation =
            node_->declare_parameter<int64_t>("confirmation_observations", 3);
        confirmation_observations_ = static_cast<int>(std::max<int64_t>(
            2, std::min<int64_t>(requested_confirmation, std::numeric_limits<int>::max())));

        // The mission's Navigator may block while polling an action. Process
        // sensor callbacks continuously in their own callback group/executor,
        // rather than depending on the mission loop calling spin_some().
        sensor_group_ = node_->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive, false);
        rclcpp::SubscriptionOptions options;
        options.callback_group = sensor_group_;

        tracks_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/person_tracks", rclcpp::QoS(1).reliable().transient_local());

        info_sub_ = node_->create_subscription<sensor_msgs::msg::CameraInfo>(
            info_topic, rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::CameraInfo::SharedPtr msg)
            {
                if (msg->width > 0 && msg->height > 0 &&
                    msg->k[0] > 0 && msg->k[4] > 0)
                    camera_info_ = msg;
                processPending();
            }, options);

        depth_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
            depth_topic, rclcpp::SensorDataQoS().keep_last(30),
            [this](sensor_msgs::msg::Image::SharedPtr msg)
            {
                depth_images_.push_back(std::move(msg));
                // Keep enough history for detector inference latency without
                // allowing the depth-image memory usage to grow indefinitely.
                while (depth_images_.size() > 120)
                    depth_images_.pop_front();
                processPending();
            }, options);

        detections_sub_ = node_->create_subscription<vision_msgs::msg::Detection2DArray>(
            detections_topic, 10,
            [this](vision_msgs::msg::Detection2DArray::SharedPtr msg)
            {
                if (!msg->detections.empty())
                {
                    pending_.push_back({std::move(msg), std::chrono::steady_clock::now()});
                    while (pending_.size() > 32)
                        pending_.pop_front();
                }
                processPending();
            }, options);

        // A timer also retries when TF becomes available just after the frame.
        retry_timer_ = node_->create_wall_timer(
            std::chrono::milliseconds(50), [this]() { processPending(); },
            sensor_group_);
        sensor_executor_.add_callback_group(sensor_group_,
                                            node_->get_node_base_interface());
        worker_ = std::thread([this]() { sensor_executor_.spin(); });

        RCLCPP_INFO(node_->get_logger(),
                    "Person localizer ready: merge distance %.2f m; minimum %d observations; independent sensor executor",
                    merge_distance_, confirmation_observations_);
    }

    ~PersonLocalizer()
    {
        stop();
    }

    void stop()
    {
        if (worker_.joinable())
        {
            sensor_executor_.cancel();
            worker_.join();
        }
    }

    std::vector<PersonTrack> confirmedSnapshot() const
    {
        std::lock_guard<std::mutex> guard(tracks_mutex_);
        std::vector<PersonTrack> confirmed;
        for (const auto &track : tracks_)
            if (isConfirmed(track))
                confirmed.push_back(track);
        return confirmed;
    }

private:
    bool isConfirmed(const PersonTrack &track) const
    {
        return track.count >= confirmation_observations_;
    }

    struct PendingDetection
    {
        vision_msgs::msg::Detection2DArray::SharedPtr msg;
        std::chrono::steady_clock::time_point arrival;
    };

    void processPending()
    {
        // This function and all sensor callbacks share a mutually exclusive
        // callback group. Never substitute the latest depth or TF for an older
        // detection just to make a match.
        while (!pending_.empty())
        {
            auto &pending = pending_.front();
            const auto &msg = *pending.msg;
            rclcpp::Time time(msg.header.stamp);
            auto age = std::chrono::steady_clock::now() - pending.arrival;

            sensor_msgs::msg::Image::SharedPtr depth;
            double nearest_gap = std::numeric_limits<double>::infinity();
            bool have_depth_at_or_after_stamp = false;
            for (const auto &candidate : depth_images_)
            {
                double offset = (rclcpp::Time(candidate->header.stamp) - time).seconds();
                if (offset >= 0.0)
                    have_depth_at_or_after_stamp = true;
                double gap = std::abs(offset);
                if (gap < nearest_gap)
                {
                    nearest_gap = gap;
                    depth = candidate;
                }
            }

            // Wait for the neighboring depth frame if it may still arrive.
            bool paired = camera_info_ && depth && nearest_gap <= depth_tolerance_ &&
                (have_depth_at_or_after_stamp || nearest_gap < 0.005 ||
                 age > std::chrono::milliseconds(200));

            bool processed = false;
            std::string tf_error;
            if (paired)
            {
                try
                {
                    auto transform = tf_buffer_->lookupTransform(
                        "map", depth->header.frame_id, time,
                        rclcpp::Duration::from_seconds(0.0));
                    processDetections(msg, *depth, transform);
                    processed = true;
                }
                catch (const tf2::TransformException &error)
                {
                    tf_error = error.what();
                }
            }

            if (processed)
            {
                pending_.pop_front();
                continue;
            }

            if (age < std::chrono::seconds(3))
                break;

            if (paired)
                RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                    "Dropped detection: timestamped camera-to-map TF unavailable: %s",
                    tf_error.c_str());
            else
                RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                    "Dropped detection: no synchronized RGB/depth pair (nearest gap %.3f s, cached depth frames %zu)",
                    nearest_gap, depth_images_.size());
            pending_.pop_front();
        }
    }

    void processDetections(const vision_msgs::msg::Detection2DArray &msg,
                           const sensor_msgs::msg::Image &depth,
                           const geometry_msgs::msg::TransformStamped &transform)
    {
        rclcpp::Time time(msg.header.stamp);
        std::lock_guard<std::mutex> guard(tracks_mutex_);

        double fx = camera_info_->k[0];
        double fy = camera_info_->k[4];
        double px = camera_info_->k[2];
        double py = camera_info_->k[5];
        double sx = static_cast<double>(depth.width) / camera_info_->width;
        double sy = static_cast<double>(depth.height) / camera_info_->height;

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

            double d = medianDepth(depth, u * sx, v * sy, width * sx, height * sy,
                                   min_depth_, max_depth_);
            if (d == 0.0)
                continue;

            geometry_msgs::msg::PointStamped optical_point;
            optical_point.header = depth.header;
            optical_point.header.stamp = msg.header.stamp;
            optical_point.point.x = (u - px) * d / fx;
            optical_point.point.y = (v - py) * d / fy;
            optical_point.point.z = d;

            geometry_msgs::msg::PointStamped map_point;
            tf2::doTransform(optical_point, map_point, transform);
            if (std::isfinite(map_point.point.x) && std::isfinite(map_point.point.y))
                addObservation(map_point.point.x, map_point.point.y, time);
        }

        publish(msg.header.stamp);
        if (!msg.detections.empty())
        {
            int confirmed = 0;
            for (const auto &track : tracks_)
                if (isConfirmed(track))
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
        clear.header.frame_id = "map";
        clear.header.stamp = stamp;
        clear.action = visualization_msgs::msg::Marker::DELETEALL;
        output.markers.push_back(clear);

        for (const auto &track : tracks_)
        {
            // Only publish tracks that meet the independent-sighting rule.
            if (!isConfirmed(track))
                continue;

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
    std::deque<PendingDetection> pending_;
    mutable std::mutex tracks_mutex_;
    std::vector<PersonTrack> tracks_;
    int next_track_id_ = 1;
    double min_depth_ = 0.4;
    double max_depth_ = 8.0;
    double depth_tolerance_ = 0.15;
    double merge_distance_ = 0.6;
    int confirmation_observations_ = 3;

    rclcpp::CallbackGroup::SharedPtr sensor_group_;
    rclcpp::TimerBase::SharedPtr retry_timer_;
    rclcpp::executors::SingleThreadedExecutor sensor_executor_;
    std::thread worker_;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr tracks_pub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detections_sub_;
};
