#pragma once

#include "KITTI_parser.hpp"

#include <filesystem>
#include <vector>

struct PhoneGpsOptions {
    double min_time_s{0.0};
    double max_horizontal_accuracy_m{15.0};
    double min_speed_mps{0.4};
};

// Phyphox "Location (GPS)" export. Accepts the CSV itself or the export directory
// that contains "Raw Data.csv".
//
// Keeps fixes at or after min_time_s whose accuracy and speed pass the cuts.
// The first kept fix is the local origin. East/north are a flat-earth projection
// around that fix. Acceleration and yaw rate stay zero so predict coasts at
// constant velocity.
std::vector<SensorPacket> loadPhyphoxGps(const std::filesystem::path& dataset, const PhoneGpsOptions& options = {});

bool isPhyphoxGps(const std::filesystem::path& dataset);
