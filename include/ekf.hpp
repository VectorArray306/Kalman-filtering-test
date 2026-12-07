#pragma once

#include <Eigen/Dense>

// State is [east, north, east_speed, north_speed, heading].
class EKF {
public:
    void init(double east, double north, double heading);
    void predict(double ax, double ay, double wz, double dt);
    void updateGPS(double gps_east, double gps_north);
    Eigen::VectorXd getState() const;

private:
    Eigen::VectorXd x_;
    Eigen::MatrixXd P_;
    Eigen::MatrixXd R_;
};
