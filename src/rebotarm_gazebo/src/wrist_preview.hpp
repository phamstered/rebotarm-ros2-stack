#pragma once

#include <cstdint>
#include <cstring>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace rebotarm_gazebo {
using Image = sensor_msgs::msg::Image;
using CameraInfo = sensor_msgs::msg::CameraInfo;

constexpr uint32_t width = 320;
constexpr uint32_t height = 200;
constexpr uint32_t stride = 4;
constexpr auto optical = "gemini305_left_wrist_color_optical_frame";

// Match Bridge downsample_image_nn and scale_intrinsics exactly. Only the
// full Gemini profile has this integer scale and calibrated optical frame.
template<typename Message>
bool full_frame(const Message& message) {
    return message.width == width * stride && message.height == height * stride &&
           message.header.frame_id == optical;
}

template<unsigned Bytes>
bool sample(const Image& source, Image& output) {
    static_assert(Bytes == 2 || Bytes == 3);
    if (!full_frame(source) || source.encoding != (Bytes == 2 ? "16UC1" : "rgb8") ||
        source.step < source.width * Bytes ||
        source.data.size() < static_cast<size_t>(source.step) * source.height) {
        return false;
    }
    output.header = source.header;
    output.encoding = source.encoding;
    output.is_bigendian = source.is_bigendian;
    output.width = width;
    output.height = height;
    output.step = width * Bytes;
    output.data.resize(output.step * height);
    for (uint32_t y = 0; y < height; ++y) {
        const auto* row = source.data.data() + static_cast<size_t>(source.step) * (stride * y);
        auto* dest = output.data.data() + output.step * y;
        for (uint32_t x = 0; x < width; ++x) {
            std::memcpy(dest + x * Bytes, row + x * stride * Bytes, Bytes);
        }
    }
    return true;
}

inline void scale(CameraInfo& info) {
    info.width = width;
    info.height = height;
    for (int i = 0; i < 6; ++i) info.k[i] /= stride;
    for (int i = 0; i < 8; ++i) info.p[i] /= stride;
}
}  // namespace rebotarm_gazebo
