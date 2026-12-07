#pragma once

#include <filesystem>
#include <vector>

struct SensorPacket {
    double timestamp{0.0};
    double gps_x{0.0};
    double gps_y{0.0};
    double gps_z{0.0};
    double ax{0.0};
    double ay{0.0};
    double az{0.0};
    double wx{0.0};
    double wy{0.0};
    double wz{0.0};
    double yaw{0.0};
    bool has_gps_update{false};
    double gt_x{0.0};
    double gt_y{0.0};
    double gt_z{0.0};
};

struct ParserOptions {
    int gps_stride{10};
    double gps_noise_std_m{1.5};
    unsigned noise_seed{1};
};

std::vector<SensorPacket> loadKittiOxts(const std::filesystem::path& dataset_root,
                                        const ParserOptions& options = {});
