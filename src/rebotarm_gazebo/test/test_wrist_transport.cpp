#include "wrist_preview.hpp"

#include <chrono>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <thread>

using namespace rebotarm_gazebo;
using namespace std::chrono_literals;

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    const auto transports = std::vector<std::string>{"image_transport/raw",
                                                     "image_transport/wrist_preview"};
    const auto node = std::make_shared<rclcpp::Node>("preview_test", "/cameras/left_arm/wrist",
        rclcpp::NodeOptions().parameter_overrides({
            rclcpp::Parameter("color.image_raw.enable_pub_plugins", transports),
            rclcpp::Parameter("depth.image_raw.enable_pub_plugins", transports),
        }).arguments({"--ros-args", "-r",
            "depth/image_raw:=aligned_depth_to_color/image_raw"}));
    auto color = image_transport::create_publisher(node.get(), "color/image_raw", rmw_qos_profile_sensor_data);
    auto depth = image_transport::create_publisher(node.get(), "depth/image_raw", rmw_qos_profile_sensor_data);
    auto info = node->create_publisher<CameraInfo>("color/camera_info", 2);
    auto ok = color.getNumSubscribers() == 0 && depth.getNumSubscribers() == 0;
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    Image rgb;
    rgb.width = 1280;
    rgb.height = 800;
    rgb.header.frame_id = optical;
    rgb.header.stamp.sec = 1234;
    rgb.step = rgb.width * 3;
    rgb.encoding = "rgb8";
    rgb.data.resize(rgb.step * rgb.height, 47);
    Image aligned = rgb;
    aligned.encoding = "16UC1";
    aligned.step = aligned.width * 2;
    aligned.data.resize(aligned.step * aligned.height, 0);
    aligned.data[0] = 19;
    CameraInfo k;
    k.width = rgb.width;
    k.height = rgb.height;
    k.k[0] = 876;
    k.header = rgb.header;
    bool rgb_seen = false, depth_seen = false, info_seen = false;
    const auto s1 = node->create_subscription<Image>("preview/color/image_raw", qos,
        [&](Image::ConstSharedPtr msg) {
            rgb_seen = msg->header == rgb.header && msg->width == 320 && msg->height == 200 &&
                       msg->encoding == "rgb8" && msg->data.at(0) == 47;
        });
    const auto s2 = node->create_subscription<Image>("preview/aligned_depth_to_color/image_raw", qos,
        [&](Image::ConstSharedPtr msg) {
            depth_seen = msg->header == rgb.header && msg->width == 320 && msg->height == 200 &&
                         msg->encoding == "16UC1" && msg->data.at(0) == 19;
        });
    const auto s3 = node->create_subscription<CameraInfo>("preview/color/camera_info", 2,
        [&](CameraInfo::ConstSharedPtr msg) {
            info_seen = msg->header == rgb.header && msg->width == 320 && msg->height == 200 &&
                        msg->k[0] == 219;
        });
    const auto end = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < end && !(rgb_seen && depth_seen && info_seen)) {
        info->publish(k);
        if (color.getNumSubscribers()) color.publish(rgb);
        if (depth.getNumSubscribers()) depth.publish(aligned);
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(20ms);
    }
    ok = ok && rgb_seen && depth_seen && info_seen;
    if (!ok) RCLCPP_ERROR(node->get_logger(), "RGB %d depth %d info %d", rgb_seen, depth_seen, info_seen);
    rclcpp::shutdown();
    return ok ? 0 : 1;
}
