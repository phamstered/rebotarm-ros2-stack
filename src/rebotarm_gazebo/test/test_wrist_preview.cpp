#include "wrist_preview.hpp"

#include <iostream>
#include <stdexcept>

using namespace rebotarm_gazebo;

void check(bool ok) {
    if (!ok) throw std::runtime_error("Wrist preview disagrees with full source");
}

template<unsigned Bytes>
void verify(const std::string& encoding) {
    Image source, preview;
    source.header.stamp.sec = 123;
    source.header.stamp.nanosec = 456;
    source.header.frame_id = optical;
    source.encoding = encoding;
    source.is_bigendian = 1;
    source.width = 1280;
    source.height = 800;
    source.step = source.width * Bytes + 5;
    source.data.resize(source.step * source.height);
    for (size_t i = 0; i < source.data.size(); ++i) source.data[i] = (i * 13) % 251;
    check(sample<Bytes>(source, preview));
    check(preview.header == source.header && preview.width == 320 && preview.height == 200);
    check(preview.encoding == encoding && preview.is_bigendian == 1 && preview.step == 320 * Bytes);
    check(preview.data.size() == 320 * 200 * Bytes);
    for (unsigned y = 0; y < 200; ++y) {
        for (unsigned x = 0; x < 320; ++x) {
            for (unsigned c = 0; c < Bytes; ++c) {
                check(preview.data[(y * 320 + x) * Bytes + c] ==
                      source.data[(y * source.height / 200) * source.step +
                                  (x * source.width / 320) * Bytes + c]);
            }
        }
    }
    source.data.pop_back();
    check(!sample<Bytes>(source, preview));
    source.data.push_back(0);
    source.step = source.width * Bytes - 1;
    check(!sample<Bytes>(source, preview));
    source.step++;
    source.width = 640;
    check(!sample<Bytes>(source, preview));
    source.width = 1280;
    source.header.frame_id = "another_camera";
    check(!sample<Bytes>(source, preview));
    source.header.frame_id = optical;
    source.encoding = "32FC1";
    check(!sample<Bytes>(source, preview));
}

int main() {
    verify<2>("16UC1");
    verify<3>("rgb8");
    CameraInfo info;
    info.header.frame_id = optical;
    info.width = 1280;
    info.height = 800;
    info.k = {800, 0, 640, 0, 801, 400, 0, 0, 1};
    info.p = {800, 0, 640, 8, 0, 801, 400, 4, 0, 0, 1, 0};
    check(full_frame(info));
    scale(info);
    check(info.width == 320 && info.height == 200 && info.k[0] == 200 && info.k[2] == 160);
    check(info.k[4] == 200.25 && info.k[5] == 100 && info.k[8] == 1);
    check(info.p[3] == 2 && info.p[7] == 1 && info.p[10] == 1);
    return 0;
}
