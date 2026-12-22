// Replaces franka_hardware/real/robot.hpp when the driver is compiled for the tests: it has the same
// functions as the original Robot class, but simulates the robot instead of connecting to one.
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <franka/exception.h>
#include <franka/robot_state.h>
#include <rclcpp/logger.hpp>

#include "franka_hardware/common/control_mode.h"
#include "franka_hardware/common/model_base.hpp"

#include <franka_msgs/srv/set_cartesian_stiffness.hpp>
#include <franka_msgs/srv/set_force_torque_collision_behavior.hpp>
#include <franka_msgs/srv/set_full_collision_behavior.hpp>
#include <franka_msgs/srv/set_joint_stiffness.hpp>
#include <franka_msgs/srv/set_load.hpp>
#include <franka_msgs/srv/set_stiffness_frame.hpp>
#include <franka_msgs/srv/set_tcp_frame.hpp>

namespace franka_hardware {

/**
 * Seven independent joints with constant inertia and damping, without gravity. The kinematics are
 * those of the Panda.
 *
 * The robot_ip is the number of the robot. It scales the external wrench, so that the tests can tell
 * the robots apart: K_F_ext_hat_K = number * [1, 2, 3, 0.1, 0.2, 0.3] and
 * O_F_ext_hat_K = number * [4, 5, 6, 0.4, 0.5, 0.6].
 */
class Robot {
 public:
  Robot(const std::string& robot_ip, const rclcpp::Logger& logger);

  void setControlMode(ControlMode mode) { control_mode_ = mode; }
  ControlMode getControlMode() { return control_mode_; }

  void initializeTorqueControl() { start(ControlMode::JointTorque); }
  void initializeJointPositionControl() { start(ControlMode::JointPosition); }
  void initializeJointVelocityControl() { start(ControlMode::JointVelocity); }
  void initializeCartesianPositionControl() { start(ControlMode::CartesianPose); }
  void initializeCartesianVelocityControl() { start(ControlMode::CartesianVelocity); }
  void initializeContinuousReading() { start(ControlMode::None); }

  void stopRobot();
  void requestBrake() {}
  bool waitForBrake(std::chrono::milliseconds /*timeout*/) { return true; }
  bool isStopped() const { return stopped_; }

  ModelBase* getModel() { return model_.get(); }
  franka::RobotState read();
  void write(const std::array<double, 7>& efforts,
             const std::array<double, 7>& joint_positions,
             const std::array<double, 7>& joint_velocities,
             const std::array<double, 16>& cartesian_positions,
             const std::array<double, 6>& cartesian_velocities,
             double period);

  bool hasError() { return has_error_; }
  void setError(bool has_error) { has_error_ = has_error; }
  void doAutomaticErrorRecovery() {}
  void setDefaultParams() {}
  bool getInitParamsSet() { return true; }

  void setJointStiffness(const franka_msgs::srv::SetJointStiffness::Request::SharedPtr&) {}
  void setCartesianStiffness(const franka_msgs::srv::SetCartesianStiffness::Request::SharedPtr&) {}
  void setLoad(const franka_msgs::srv::SetLoad::Request::SharedPtr&) {}
  void setTCPFrame(const franka_msgs::srv::SetTCPFrame::Request::SharedPtr&) {}
  void setStiffnessFrame(const franka_msgs::srv::SetStiffnessFrame::Request::SharedPtr&) {}
  void setForceTorqueCollisionBehavior(
      const franka_msgs::srv::SetForceTorqueCollisionBehavior::Request::SharedPtr&) {}
  void setFullCollisionBehavior(
      const franka_msgs::srv::SetFullCollisionBehavior::Request::SharedPtr&) {}

  std::mutex read_mutex_;

 private:
  void start(ControlMode loop);

  std::mutex state_mutex_;
  franka::RobotState state_;
  std::unique_ptr<ModelBase> model_;
  ControlMode control_mode_{ControlMode::None};
  std::atomic<ControlMode> loop_{ControlMode::None};
  std::atomic_bool stopped_{true};
  std::atomic_bool has_error_{false};
};

}  // namespace franka_hardware
