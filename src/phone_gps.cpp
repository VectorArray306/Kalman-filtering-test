#include "phone_gps.hpp"

#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace {

constexpr double kEarthRadiusM = 6378137.0;
constexpr double kDegToRad = 0.01745329251994329577;

std::filesystem::path phyphoxCsv(const std::filesystem::path& dataset) {
    if (std::filesystem::is_regular_file(dataset)) {
        return dataset;
    }
    const auto nested = dataset / "Raw Data.csv";
    if (std::filesystem::is_regular_file(nested)) {
        return nested;
    }
    throw std::runtime_error("No phyphox Raw Data.csv under " + dataset.string());
}

std::string unquote(std::string field) {
    if (field.size() >= 2 && field.front() == '"' && field.back() == '"') {
        field = field.substr(1, field.size() - 2);
    }
    return field;
}

std::vector<std::string> splitTab(const std::string& line) {
    std::vector<std::string> fields;
    std::stringstream stream(line);
    std::string field;
    while (std::getline(stream, field, '\t')) {
        fields.push_back(unquote(field));
    }
    return fields;
}

double parseDouble(const std::string& text) {
    if (text.empty() || text == "NaN" || text == "nan") {
        return std::numeric_limits<double>::quiet_NaN();
    }
    try {
        return std::stod(text);
    } catch (const std::exception&) {
        return std::numeric_limits<double>::quiet_NaN();
    }
}

}  // namespace

bool isPhyphoxGps(const std::filesystem::path& dataset) {
    if (std::filesystem::is_regular_file(dataset)) {
        return dataset.filename() == "Raw Data.csv";
    }
    return std::filesystem::is_regular_file(dataset / "Raw Data.csv");
}

std::vector<SensorPacket> loadPhyphoxGps(const std::filesystem::path& dataset,
                                         const PhoneGpsOptions& options) {
    std::ifstream in(phyphoxCsv(dataset));
    if (!in) {
        throw std::runtime_error("Cannot open phyphox GPS export " + dataset.string());
    }

    std::string header_line;
    if (!std::getline(in, header_line)) {
        throw std::runtime_error("Empty phyphox GPS export");
    }
    if (!header_line.empty() && header_line.back() == '\r') {
        header_line.pop_back();
    }

    const auto headers = splitTab(header_line);
    std::unordered_map<std::string, int> column;
    for (int i = 0; i < static_cast<int>(headers.size()); ++i) {
        column[headers[i]] = i;
    }
    const char* required[] = {"Time (s)", "Latitude (°)", "Longitude (°)",
                              "Speed (m/s)", "Direction (°)", "Horizontal Accuracy (m)"};
    for (const char* name : required) {
        if (!column.count(name)) {
            throw std::runtime_error(std::string("Phyphox GPS export is missing column ") + name);
        }
    }

    struct Fix {
        double time{};
        double lat{};
        double lon{};
        double speed{};
        double direction_deg{};
        double accuracy{};
    };
    std::vector<Fix> kept;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (line.empty()) {
            continue;
        }
        const auto fields = splitTab(line);
        auto value = [&](const char* name) {
            const int index = column[name];
            if (index >= static_cast<int>(fields.size())) {
                return std::numeric_limits<double>::quiet_NaN();
            }
            return parseDouble(fields[index]);
        };

        Fix fix;
        fix.time = value("Time (s)");
        fix.lat = value("Latitude (°)");
        fix.lon = value("Longitude (°)");
        fix.speed = value("Speed (m/s)");
        fix.direction_deg = value("Direction (°)");
        fix.accuracy = value("Horizontal Accuracy (m)");
        if (!std::isfinite(fix.time) || !std::isfinite(fix.lat) || !std::isfinite(fix.lon)
            || !std::isfinite(fix.speed) || !std::isfinite(fix.direction_deg)
            || !std::isfinite(fix.accuracy)) {
            continue;
        }
        if (fix.time < options.min_time_s || fix.accuracy > options.max_horizontal_accuracy_m
            || fix.speed <= options.min_speed_mps) {
            continue;
        }
        kept.push_back(fix);
    }

    if (kept.empty()) {
        throw std::runtime_error("No phyphox GPS fixes passed the time, accuracy, and speed cuts");
    }

    const double lat0 = kept.front().lat * kDegToRad;
    const double lon0_deg = kept.front().lon;
    const double t0 = kept.front().time;
    const double yaw0 = kept.front().direction_deg * kDegToRad;

    std::vector<SensorPacket> packets;
    packets.reserve(kept.size());
    for (const Fix& fix : kept) {
        SensorPacket packet;
        packet.timestamp = fix.time - t0;
        packet.gps_x = kEarthRadiusM * (fix.lon - lon0_deg) * kDegToRad * std::cos(lat0);
        packet.gps_y = kEarthRadiusM * (fix.lat * kDegToRad - lat0);
        packet.yaw = yaw0;
        packet.has_gps_update = true;
        packet.gt_x = packet.gps_x;
        packet.gt_y = packet.gps_y;
        packets.push_back(packet);
    }
    return packets;
}
