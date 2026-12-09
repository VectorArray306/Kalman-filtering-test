#include "ekf.hpp"
#include "KITTI_parser.hpp"
#include "phone_gps.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {

std::filesystem::path findDataset(const std::filesystem::path& requested) {
    if (std::filesystem::exists(requested)) {
        return requested;
    }
    auto dir = std::filesystem::current_path();
    for (int depth = 0; depth < 6; ++depth) {
        const auto candidate = dir / requested;
        if (std::filesystem::exists(candidate)) {
            return candidate;
        }
        if (!dir.has_parent_path() || dir.parent_path() == dir) {
            break;
        }
        dir = dir.parent_path();
    }
    return requested;
}

void writeCsv(const std::filesystem::path& path,
              const std::vector<SensorPacket>& packets,
              const std::vector<double>& imu_x,
              const std::vector<double>& imu_y,
              const std::vector<double>& ekf_x,
              const std::vector<double>& ekf_y) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out) {
        throw std::runtime_error("Cannot open " + path.string());
    }
    out << "timestamp,gt_x,gt_y,noisy_gps_x,noisy_gps_y,imu_only_x,imu_only_y,ekf_x,ekf_y\n";
    out.setf(std::ios::fixed);
    out.precision(6);
    for (size_t i = 0; i < packets.size(); ++i) {
        const auto& packet = packets[i];
        out << packet.timestamp << ','
            << packet.gt_x << ',' << packet.gt_y << ',';
        if (packet.has_gps_update) {
            out << packet.gps_x << ',' << packet.gps_y << ',';
        } else {
            out << "nan,nan,";
        }
        out << imu_x[i] << ',' << imu_y[i] << ','
            << ekf_x[i] << ',' << ekf_y[i] << '\n';
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        std::filesystem::path requested;
        if (argc >= 2) {
            requested = argv[1];
        } else {
            requested = "data/sample_oxts";
        }
        const auto dataset = findDataset(requested);
        const bool phone = isPhyphoxGps(dataset);
        const auto packets = phone ? loadPhyphoxGps(dataset) : loadKittiOxts(dataset);
        if (packets.empty()) {
            std::cerr << "No packets in " << dataset << '\n';
            return 1;
        }

        EKF ekf;
        ekf.init(packets.front().gt_x, packets.front().gt_y, packets.front().yaw);

        double imu_x = packets.front().gt_x;
        double imu_y = packets.front().gt_y;
        double imu_vx = 0.0;
        double imu_vy = 0.0;
        double imu_yaw = packets.front().yaw;

        std::vector<double> imu_xs(packets.size());
        std::vector<double> imu_ys(packets.size());
        std::vector<double> ekf_xs(packets.size());
        std::vector<double> ekf_ys(packets.size());

        for (size_t i = 0; i < packets.size(); ++i) {
            const auto& packet = packets[i];
            if (i > 0) {
                const double dt = packet.timestamp - packets[i - 1].timestamp;
                if (dt > 0.0 && std::isfinite(dt)) {
                    ekf.predict(packet.ax, packet.ay, packet.wz, dt);

                    const double c = std::cos(imu_yaw);
                    const double s = std::sin(imu_yaw);
                    const double a_east = packet.ax * c - packet.ay * s;
                    const double a_north = packet.ax * s + packet.ay * c;
                    imu_x += imu_vx * dt + 0.5 * a_east * dt * dt;
                    imu_y += imu_vy * dt + 0.5 * a_north * dt * dt;
                    imu_vx += a_east * dt;
                    imu_vy += a_north * dt;
                    imu_yaw += packet.wz * dt;
                }
            }
            if (packet.has_gps_update) {
                ekf.updateGPS(packet.gps_x, packet.gps_y);
            }

            const Eigen::VectorXd state = ekf.getState();
            imu_xs[i] = imu_x;
            imu_ys[i] = imu_y;
            if (state.size() > 0) {
                ekf_xs[i] = state(0);
            } else {
                ekf_xs[i] = std::numeric_limits<double>::quiet_NaN();
            }
            if (state.size() > 1) {
                ekf_ys[i] = state(1);
            } else {
                ekf_ys[i] = std::numeric_limits<double>::quiet_NaN();
            }
        }

        const auto csv_path = std::filesystem::current_path() / "output" / "trajectory.csv";
        writeCsv(csv_path, packets, imu_xs, imu_ys, ekf_xs, ekf_ys);
        std::cout << "Loaded " << packets.size() << (phone ? " phone GPS fixes from " : " OXTS frames from ")
                  << dataset << '\n'
                  << "Wrote " << csv_path << '\n';
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "Error: " << ex.what() << '\n';
        return 1;
    }
}
