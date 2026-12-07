#include "ekf.hpp"

#include <cmath>

namespace {
constexpr double kPi = 3.14159265358979323846;

double wrapAngle(double angle) {
    while (angle > kPi)
        angle -= 2.0 * kPi;
    while (angle < -kPi)
        angle += 2.0 * kPi;

    return angle;
}
}

void EKF::init(double east, double north, double heading) {
    x_ = Eigen::VectorXd::Zero(5); // Initialise state vector with 0's
    x_ << east, north, 0.0, 0.0, heading; // Appending the state vector

    P_ = Eigen::MatrixXd::Identity(5, 5) * 0.01;
    P_(2, 2) = 1e-4;
    P_(3, 3) = 1e-4;
    P_(4, 4) = 1e-4;

    R_ = Eigen::MatrixXd::Identity(2, 2) * 2.25;
}

void EKF::predict(double ax, double ay, double wz, double dt) {
    if (dt <= 0.0)
        return;

    const double heading = x_(4);
    const double c = std::cos(heading);
    const double s = std::sin(heading);
    const double a_east = ax * c - ay * s;
    const double a_north = ax * s + ay * c;

    x_(0) += x_(2) * dt + 0.5 * a_east * dt * dt;
    x_(1) += x_(3) * dt + 0.5 * a_north * dt * dt;
    x_(2) += a_east * dt;
    x_(3) += a_north * dt;
    x_(4) = wrapAngle(heading + wz * dt);

    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(5, 5);
    const double d_east = -ax * s - ay * c;
    const double d_north = ax * c - ay * s;
    F(0, 2) = dt;
    F(1, 3) = dt;
    F(0, 4) = 0.5 * dt * dt * d_east;
    F(1, 4) = 0.5 * dt * dt * d_north;
    F(2, 4) = dt * d_east;
    F(3, 4) = dt * d_north;

    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(5, 5);
    Q(0, 0) = 0.002 * dt;
    Q(1, 1) = 0.002 * dt;
    Q(2, 2) = 0.002 * dt;
    Q(3, 3) = 0.002 * dt;
    Q(4, 4) = 0.0001 * dt;

    P_ = F * P_ * F.transpose() + Q;
}

void EKF::updateGPS(double gps_east, double gps_north) {
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(2, 5);
    H(0, 0) = 1.0;
    H(1, 1) = 1.0;

    Eigen::Vector2d z;
    z << gps_east, gps_north;
    const Eigen::Vector2d error = z - H * x_;
    const Eigen::Matrix2d S = H * P_ * H.transpose() + R_;
    const Eigen::MatrixXd K = P_ * H.transpose() * S.inverse();

    x_ += K * error;
    x_(4) = wrapAngle(x_(4));

    const Eigen::MatrixXd I = Eigen::MatrixXd::Identity(5, 5);
    P_ = (I - K * H) * P_;
}

Eigen::VectorXd EKF::getState() const {
    return x_;
}
