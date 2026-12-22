#pragma once

#include <Eigen/Dense>

// Position and velocity: franka_description 2.9.0, the rest: libfranka 0.20.5 (rate_limiting.h).
// Valid for the Franka Research 3 (FR3) with system version 5.9.0 or newer.
namespace fr3_limits {
// Joint limits
const Eigen::Matrix<double, 7, 1> q_max = // max joint angles (rad)
    (Eigen::Matrix<double, 7, 1>() <<
    2.9007, 1.8361, 2.9007, -0.1169, 2.8763, 4.6216, 3.0508).finished();
const Eigen::Matrix<double, 7, 1> q_min = // min joint angles (rad)
    (Eigen::Matrix<double, 7, 1>() <<
    -2.9007, -1.8361, -2.9007, -3.0770, -2.8763, 0.4398, -3.0508).finished();
const Eigen::Matrix<double, 7, 1> qD_max = // max joint velocity (rad/s)
    (Eigen::Matrix<double, 7, 1>() <<
    2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26).finished();
const Eigen::Matrix<double, 7, 1> qDD_max = // max joint acceleration (rad/s²)
    (Eigen::Matrix<double, 7, 1>() <<
    10, 10, 10, 10, 10, 10, 10).finished();
// Close to the joint limits the FR3 has to be slower than qD_max, see robot_limits.h
const Eigen::Matrix<double, 7, 1> qD_offset = // velocity offset (rad/s)
    (Eigen::Matrix<double, 7, 1>() <<
    0.6520, 0.2500, 0.2005, 0.3542, 0.5738, 0.4885, 0.4592).finished();
const Eigen::Matrix<double, 7, 1> qDD_brake = // deceleration limit (rad/s²)
    (Eigen::Matrix<double, 7, 1>() <<
    6.0, 2.585, 3.5, 4.0, 17.0, 5.5, 17.0).finished();
// Cartesian limits
const double tD_max = 3.0; // m/s, max translational velocity
const double rD_max = 2.5; // rad/s max rotational velocity

}
