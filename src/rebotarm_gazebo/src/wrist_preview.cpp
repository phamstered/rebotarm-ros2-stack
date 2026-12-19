#include "wrist_preview.hpp"

#include <cstdlib>
#include <image_transport/publisher_plugin.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace rebotarm_gazebo {

// Publishes ordinary sensor_msgs directly inside the driver. In particular,
// never subscribe to the full Image topics just to make a smaller copy.
class WristPreview final : public image_transport::PublisherPlugin {
public:
    std::string getTransportName() const override { return "wrist_preview"; }

    void advertiseImpl(rclcpp::Node* node, const std::string& base, rmw_qos_profile_t) override {
        shutdown();
        // Some camera drivers load every installed plugin. Opt in only from
        // our full-frame launch, including when both cameras share a host.
        const auto* enabled = std::getenv("REBOTARM_GEMINI_PREVIEW");
        if (!enabled || std::string(enabled) != "1" ||
            std::string(node->get_namespace()) != "/cameras/left_arm/wrist") return;
        const auto topic = node->get_node_topics_interface()->resolve_topic_name(base);
        const std::string root = "/cameras/left_arm/wrist/";
        color_ = topic == root + "color/image_raw";
        if (!color_ && topic != root + "aligned_depth_to_color/image_raw" &&
            topic != root + "depth/image_raw") return;
        const auto preview = root + "preview/";
        image_ = node->create_publisher<Image>(
            preview + (color_ ? "color/image_raw" : "aligned_depth_to_color/image_raw"),
            rclcpp::SensorDataQoS().keep_last(1));
        if (color_) {
            const auto info = node->create_publisher<CameraInfo>(preview + "color/camera_info", 2);
            info_ = node->create_subscription<CameraInfo>(
                root + "color/camera_info", 2, [info](CameraInfo::UniquePtr msg) {
                    if (info->get_subscription_count() && full_frame(*msg)) {
                        scale(*msg);
                        info->publish(std::move(msg));
                    }
                });
        }
    }

    size_t getNumSubscribers() const override {
        return image_ ? image_->get_subscription_count() : 0;
    }

    std::string getTopic() const override { return image_ ? image_->get_topic_name() : ""; }

    void publish(const Image& message) const override {
        if (!getNumSubscribers()) return;
        auto output = std::make_unique<Image>();
        if (color_ ? sample<3>(message, *output) : sample<2>(message, *output)) {
            image_->publish(std::move(output));
        }
    }

    void shutdown() override {
        info_.reset();
        image_.reset();
    }

private:
    bool color_ = false;
    rclcpp::Publisher<Image>::SharedPtr image_;
    rclcpp::Subscription<CameraInfo>::SharedPtr info_;
};
}  // namespace rebotarm_gazebo

PLUGINLIB_EXPORT_CLASS(rebotarm_gazebo::WristPreview, image_transport::PublisherPlugin)
