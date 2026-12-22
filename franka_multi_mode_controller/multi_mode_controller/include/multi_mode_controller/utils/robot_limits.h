#pragma once

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string>

#include <Eigen/Dense>

#include <multi_mode_controller/utils/fr3_limits.h>
#include <multi_mode_controller/utils/panda_limits.h>

/**
 * The limits of the robot in use. To add a robot, add a file like fr3_limits.h and an entry in
 * forRobot().
 */
namespace robot_limits {

using Vector7d = Eigen::Matrix<double, 7, 1>;

struct RobotLimits {
  std::string robot_type;
  Vector7d q_min, q_max;    // joint angles (rad)
  Vector7d qD_max;          // joint velocity (rad/s)
  Vector7d qDD_max;         // joint acceleration (rad/s²)
  double tD_max, rD_max;    // translational (m/s) and rotational velocity (rad/s)
  // Only for robots whose velocity limit depends on the position, otherwise zero
  Vector7d qD_offset = Vector7d::Zero();
  Vector7d qDD_brake = Vector7d::Zero();

  /**
   * The maximum speed of a joint that is at position q and moves in the given direction.
   * Like getUpperJointVelocityLimits and getLowerJointVelocityLimits of libfranka 0.20.5.
   */
  double maxSpeed(int joint, double q, bool towards_q_max) const {
    if (qDD_brake[joint] == 0) {
      return qD_max[joint];
    }
    const double distance = towards_q_max ? q_max[joint] - q : q - q_min[joint];
    const double speed =
        std::sqrt(2 * qDD_brake[joint] * std::max(0.0, distance)) - qD_offset[joint];
    return std::min(qD_max[joint], std::max(0.0, speed));
  }

  /**
   * Returns the index of the first joint that is too fast for its position, or -1.
   */
  int findTooFastJoint(const Vector7d& q, const Vector7d& qD) const {
    for (int i = 0; i < 7; ++i) {
      if (!(std::abs(qD[i]) <= maxSpeed(i, q[i], qD[i] > 0) + 1e-6)) {
        return i;
      }
    }
    return -1;
  }
};

inline RobotLimits forRobot(const std::string& robot_type) {
  RobotLimits limits;
  limits.robot_type = robot_type;
  if (robot_type == "panda") {
    limits.q_min = panda_limits::q_min;
    limits.q_max = panda_limits::q_max;
    limits.qD_max = panda_limits::qD_max;
    limits.qDD_max = panda_limits::qDD_max;
    limits.tD_max = panda_limits::tD_max;
    limits.rD_max = panda_limits::rD_max;
  } else if (robot_type == "fr3") {
    limits.q_min = fr3_limits::q_min;
    limits.q_max = fr3_limits::q_max;
    limits.qD_max = fr3_limits::qD_max;
    limits.qDD_max = fr3_limits::qDD_max;
    limits.tD_max = fr3_limits::tD_max;
    limits.rD_max = fr3_limits::rD_max;
    limits.qD_offset = fr3_limits::qD_offset;
    limits.qDD_brake = fr3_limits::qDD_brake;
  } else {
    throw std::invalid_argument("Unknown robot type '" + robot_type +
                                "' in FRANKA_ROBOT_TYPE, it has to be panda or fr3.");
  }
  return limits;
}

/**
 * The robot is given by the environment variable FRANKA_ROBOT_TYPE. The docker image sets it, and
 * the launch files set it to their argument robot_type.
 */
inline const RobotLimits& current() {
  static const RobotLimits limits = [] {
    const char* robot_type = std::getenv("FRANKA_ROBOT_TYPE");
    return forRobot(robot_type != nullptr && *robot_type != '\0' ? robot_type : "panda");
  }();
  return limits;
}

}
