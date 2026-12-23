#pragma once

// Simulation counterparts of the real-robot service servers (franka_param_service_server.hpp and
// franka_error_recovery_service_server.hpp). Same node names (<robot>_param_service_server,
// <robot>_error_recovery_service_server) and service names/types, so that application code does
// not need to know whether it runs against MuJoCo or libfranka.
//
// Behaviour in simulation:
//  - set_load: stored in RobotSim; its gravity is compensated and it is reported in the robot
//    state (m_load, F_x_Cload, I_load), like libfranka does.
//  - set_force_torque_collision_behavior / set_full_collision_behavior: stored and reported via
//    collisionThresholds() (libfranka's own reflex is not emulated).
//  - set_joint_stiffness / set_cartesian_stiffness / set_tcp_frame / set_stiffness_frame: accepted
//    and logged (they only affect libfranka-internal controllers / frames that the sim does not use).
//  - error_recovery: always succeeds (the sim never enters libfranka's reflex mode).

#include <array>
#include <memory>
#include <mutex>
#include <string>

#include <franka_msgs/srv/error_recovery.hpp>
#include <franka_msgs/srv/set_cartesian_stiffness.hpp>
#include <franka_msgs/srv/set_force_torque_collision_behavior.hpp>
#include <franka_msgs/srv/set_full_collision_behavior.hpp>
#include <franka_msgs/srv/set_joint_stiffness.hpp>
#include <franka_msgs/srv/set_load.hpp>
#include <franka_msgs/srv/set_stiffness_frame.hpp>
#include <franka_msgs/srv/set_tcp_frame.hpp>
#include <rclcpp/rclcpp.hpp>

#include "franka_hardware/sim/robot_sim.hpp"

namespace franka_hardware {

struct SimCollisionThresholds {
  std::array<double, 7> lower_torque{};
  std::array<double, 7> upper_torque{};
  std::array<double, 6> lower_force{};
  std::array<double, 6> upper_force{};
  bool set = false;
};

class FrankaSimParamServiceServer : public rclcpp::Node {
 public:
  FrankaSimParamServiceServer(const rclcpp::NodeOptions& options,
                              RobotSim* robot,
                              const std::string& prefix);
  SimCollisionThresholds collisionThresholds();

 private:
  RobotSim* robot_;
  std::mutex mutex_;
  SimCollisionThresholds thresholds_;

  rclcpp::Service<franka_msgs::srv::SetJointStiffness>::SharedPtr set_joint_stiffness_service_;
  rclcpp::Service<franka_msgs::srv::SetCartesianStiffness>::SharedPtr
      set_cartesian_stiffness_service_;
  rclcpp::Service<franka_msgs::srv::SetTCPFrame>::SharedPtr set_tcp_frame_service_;
  rclcpp::Service<franka_msgs::srv::SetStiffnessFrame>::SharedPtr set_stiffness_frame_service_;
  rclcpp::Service<franka_msgs::srv::SetForceTorqueCollisionBehavior>::SharedPtr
      set_force_torque_collision_behavior_service_;
  rclcpp::Service<franka_msgs::srv::SetFullCollisionBehavior>::SharedPtr
      set_full_collision_behavior_service_;
  rclcpp::Service<franka_msgs::srv::SetLoad>::SharedPtr set_load_service_;
};

class FrankaSimErrorRecoveryServiceServer : public rclcpp::Node {
 public:
  FrankaSimErrorRecoveryServiceServer(const rclcpp::NodeOptions& options,
                                      const std::string& prefix);

 private:
  rclcpp::Service<franka_msgs::srv::ErrorRecovery>::SharedPtr error_recovery_service_;
};

}  // namespace franka_hardware
