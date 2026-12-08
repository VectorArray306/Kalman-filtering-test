#include "KITTI_parser.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {

constexpr double kWgs84A = 6378137.0;
constexpr double kWgs84E2 = 6.69437999014e-3;
constexpr double kDegToRad = 0.01745329251994329577;

struct CivilTime {
    int year{};
    int month{};
    int day{};
    int hour{};
    int minute{};
    double second{};
};

double daysSinceUnixEpoch(int year, int month, int day) {
    year -= (month <= 2);
    int year_for_era;
    if (year >= 0) {
        year_for_era = year;
    } else {
        year_for_era = year - 399;
    }
    const int era = year_for_era / 400;
    const unsigned yoe = static_cast<unsigned>(year - era * 400);
    int month_offset;
    if (month > 2) {
        month_offset = -3;
    } else {
        month_offset = 9;
    }
    const unsigned doy = (153 * (month + month_offset) + 2) / 5 + day - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return static_cast<double>(era * 146097 + static_cast<int>(doe) - 719468);
}

double civilToUnixSeconds(const CivilTime& t) {
    return daysSinceUnixEpoch(t.year, t.month, t.day) * 86400.0
           + t.hour * 3600.0 + t.minute * 60.0 + t.second;
}

CivilTime parseKittiTimestamp(const std::string& line) {
    CivilTime t;
    if (std::sscanf(line.c_str(), "%d-%d-%d %d:%d:%lf",
                    &t.year, &t.month, &t.day, &t.hour, &t.minute, &t.second) != 6) {
        throw std::runtime_error("Bad OXTS timestamp: " + line);
    }
    return t;
}

std::filesystem::path oxtsRoot(const std::filesystem::path& dataset_root) {
    if (std::filesystem::is_directory(dataset_root / "oxts" / "data")) {
        return dataset_root / "oxts";
    }
    if (std::filesystem::is_directory(dataset_root / "data")) {
        return dataset_root;
    }
    throw std::runtime_error(
        "No OXTS data under " + dataset_root.string()
        + " (expected oxts/data/*.txt or data/*.txt)");
}

struct TangentPlane {
    double lat0{0.0};
    double lon0{0.0};
    double alt0{0.0};
    double radius_north{kWgs84A};
    double radius_east{kWgs84A};

    void setOrigin(double lat_deg, double lon_deg, double alt_m) {
        lat0 = lat_deg * kDegToRad;
        lon0 = lon_deg * kDegToRad;
        alt0 = alt_m;
        const double sin_lat = std::sin(lat0);
        const double denom = std::sqrt(1.0 - kWgs84E2 * sin_lat * sin_lat);
        const double rn = kWgs84A / denom;
        radius_east = rn * std::cos(lat0);
        radius_north = kWgs84A * (1.0 - kWgs84E2) / (denom * denom * denom);
    }

    void toEnu(double lat_deg, double lon_deg, double alt_m,
               double& east, double& north, double& up) const {
        const double lat = lat_deg * kDegToRad;
        const double lon = lon_deg * kDegToRad;
        east = (lon - lon0) * radius_east;
        north = (lat - lat0) * radius_north;
        up = alt_m - alt0;
    }
};

}  // namespace

std::vector<SensorPacket> loadKittiOxts(const std::filesystem::path& dataset_root,
                                        const ParserOptions& options) {
    const auto root = oxtsRoot(dataset_root);
    const auto data_dir = root / "data";

    std::vector<std::filesystem::path> files;
    for (const auto& entry : std::filesystem::directory_iterator(data_dir)) {
        if (entry.is_regular_file() && entry.path().extension() == ".txt") {
            files.push_back(entry.path());
        }
    }
    std::sort(files.begin(), files.end());
    if (files.empty()) {
        throw std::runtime_error("No OXTS frames in " + data_dir.string());
    }

    std::vector<double> absolute_times;
    absolute_times.reserve(files.size());
    const auto stamp_path = root / "timestamps.txt";
    if (std::filesystem::is_regular_file(stamp_path)) {
        std::ifstream stamps(stamp_path);
        std::string line;
        while (std::getline(stamps, line)) {
            if (line.empty()) {
                continue;
            }
            absolute_times.push_back(civilToUnixSeconds(parseKittiTimestamp(line)));
        }
        if (absolute_times.size() != files.size()) {
            throw std::runtime_error(
                "timestamps.txt has " + std::to_string(absolute_times.size())
                + " rows but data/ has " + std::to_string(files.size()) + " frames");
        }
    } else {
        for (size_t i = 0; i < files.size(); ++i) {
            absolute_times.push_back(0.01 * static_cast<double>(i));
        }
    }
    const double t0 = absolute_times.front();

    std::mt19937 rng(options.noise_seed);
    std::normal_distribution<double> noise(0.0, options.gps_noise_std_m);
    const int stride = std::max(1, options.gps_stride);

    std::vector<SensorPacket> packets;
    packets.reserve(files.size());
    TangentPlane plane;
    bool origin_set = false;

    for (size_t i = 0; i < files.size(); ++i) {
        std::ifstream in(files[i]);
        if (!in) {
            throw std::runtime_error("Failed to open " + files[i].string());
        }
        std::string line;
        if (!std::getline(in, line)) {
            throw std::runtime_error("Empty OXTS file " + files[i].string());
        }

        std::istringstream iss(line);
        double fields[30];
        for (double& field : fields) {
            if (!(iss >> field)) {
                throw std::runtime_error("Expected 30 values in " + files[i].string());
            }
        }

        const double lat = fields[0];
        const double lon = fields[1];
        const double alt = fields[2];
        if (!origin_set) {
            plane.setOrigin(lat, lon, alt);
            origin_set = true;
        }

        double east = 0.0;
        double north = 0.0;
        double up = 0.0;
        plane.toEnu(lat, lon, alt, east, north, up);

        SensorPacket packet;
        packet.timestamp = absolute_times[i] - t0;
        packet.gt_x = east;
        packet.gt_y = north;
        packet.gt_z = up;
        packet.gps_x = east;
        packet.gps_y = north;
        packet.gps_z = up;
        packet.yaw = fields[5];
        packet.ax = fields[11];
        packet.ay = fields[12];
        packet.az = fields[13];
        packet.wx = fields[17];
        packet.wy = fields[18];
        packet.wz = fields[19];
        packet.has_gps_update = (static_cast<int>(i) % stride) == 0;
        if (packet.has_gps_update && options.gps_noise_std_m > 0.0) {
            packet.gps_x += noise(rng);
            packet.gps_y += noise(rng);
        }
        packets.push_back(packet);
    }
    return packets;
}
