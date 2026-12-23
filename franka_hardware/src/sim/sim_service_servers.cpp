#include "franka_hardware/sim/sim_service_servers.hpp"

#include <functional>

namespace franka_hardware {

using namespace std::placeholders;  // NOLINT

FrankaSimParamServiceServer::FrankaSimParamServiceServer(const rclcpp::NodeOptions& options,
                                                         RobotSim* robot,
                                                         const std::string& prefix)
    : rclcpp::Node(prefix + "param_service_server", options), robot_(robot) {
  set_joint_stiffness_service_ = create_service<franka_msgs::srv::SetJointStiffness>(
      "~/set_joint_stiffness",
      [this](const std::shared_ptr<franka_msgs::srv::SetJointStiffness::Request> /*req*/,
             std::shared_ptr<franka_msgs::srv::SetJointStiffness::Response> res) {
        RCLCPP_INFO(get_logger(), "[sim] set_joint_stiffness accepted (no effect in simulation)");
        res->success = true;
      });
  set_cartesian_stiffness_service_ = create_service<franka_msgs::srv::SetCartesianStiffness>(
      "~/set_cartesian_stiffness",
      [this](const std::shared_ptr<franka_msgs::srv::SetCartesianStiffness::Request> /*req*/,
             std::shared_ptr<franka_msgs::srv::SetCartesianStiffness::Response> res) {
        RCLCPP_INFO(get_logger(),
                    "[sim] set_cartesian_stiffness accepted (no effect in simulation)");
        res->success = true;
      });
  set_tcp_frame_service_ = create_service<franka_msgs::srv::SetTCPFrame>(
      "~/set_tcp_frame",
      [this](const std::shared_ptr<franka_msgs::srv::SetTCPFrame::Request> /*req*/,
             std::shared_ptr<franka_msgs::srv::SetTCPFrame::Response> res) {
        RCLCPP_WARN(get_logger(),
                    "[sim] set_tcp_frame accepted but not applied: the sim EE frame is the MJCF "
                    "<arm>_ee_site");
        res->success = true;
      });
  set_stiffness_frame_service_ = create_service<franka_msgs::srv::SetStiffnessFrame>(
      "~/set_stiffness_frame",
      [this](const std::shared_ptr<franka_msgs::srv::SetStiffnessFrame::Request> /*req*/,
             std::shared_ptr<franka_msgs::srv::SetStiffnessFrame::Response> res) {
        RCLCPP_WARN(get_logger(), "[sim] set_stiffness_frame accepted but not applied (K = EE)");
        res->success = true;
      });
  set_force_torque_collision_behavior_service_ =
      create_service<franka_msgs::srv::SetForceTorqueCollisionBehavior>(
          "~/set_force_torque_collision_behavior",
          [this](const std::shared_ptr<franka_msgs::srv::SetForceTorqueCollisionBehavior::Request>
                     req,
                 std::shared_ptr<franka_msgs::srv::SetForceTorqueCollisionBehavior::Response>
                     res) {
            std::lock_guard<std::mutex> lock(mutex_);
            thresholds_.lower_torque = req->lower_torque_thresholds_nominal;
            thresholds_.upper_torque = req->upper_torque_thresholds_nominal;
            thresholds_.lower_force = req->lower_force_thresholds_nominal;
            thresholds_.upper_force = req->upper_force_thresholds_nominal;
            thresholds_.set = true;
            RCLCPP_INFO(get_logger(),
                        "[sim] collision behavior stored (libfranka reflex not emulated)");
            res->success = true;
          });
  set_full_collision_behavior_service_ =
      create_service<franka_msgs::srv::SetFullCollisionBehavior>(
          "~/set_full_collision_behavior",
          [this](const std::shared_ptr<franka_msgs::srv::SetFullCollisionBehavior::Request> req,
                 std::shared_ptr<franka_msgs::srv::SetFullCollisionBehavior::Response> res) {
            std::lock_guard<std::mutex> lock(mutex_);
            thresholds_.lower_torque = req->lower_torque_thresholds_nominal;
            thresholds_.upper_torque = req->upper_torque_thresholds_nominal;
            thresholds_.lower_force = req->lower_force_thresholds_nominal;
            thresholds_.upper_force = req->upper_force_thresholds_nominal;
            thresholds_.set = true;
            RCLCPP_INFO(get_logger(),
                        "[sim] full collision behavior stored (libfranka reflex not emulated)");
            res->success = true;
          });
  set_load_service_ = create_service<franka_msgs::srv::SetLoad>(
      "~/set_load", [this](const std::shared_ptr<franka_msgs::srv::SetLoad::Request> req,
                           std::shared_ptr<franka_msgs::srv::SetLoad::Response> res) {
        if (req->mass < 0.0) {
          res->success = false;
          res->error = "mass must be >= 0";
          return;
        }
        robot_->setLoad(req->mass, req->center_of_mass, req->load_inertia);
        RCLCPP_INFO(get_logger(), "[sim] load set: m = %.3f kg, F_x_C = [%.3f %.3f %.3f]",
                    req->mass, req->center_of_mass[0], req->center_of_mass[1],
                    req->center_of_mass[2]);
        res->success = true;
      });
}

SimCollisionThresholds FrankaSimParamServiceServer::collisionThresholds() {
  std::lock_guard<std::mutex> lock(mutex_);
  return thresholds_;
}

FrankaSimErrorRecoveryServiceServer::FrankaSimErrorRecoveryServiceServer(
    const rclcpp::NodeOptions& options,
    const std::string& prefix)
    : rclcpp::Node(prefix + "error_recovery_service_server", options) {
  error_recovery_service_ = create_service<franka_msgs::srv::ErrorRecovery>(
      "~/error_recovery",
      [this](const std::shared_ptr<franka_msgs::srv::ErrorRecovery::Request> /*req*/,
             std::shared_ptr<franka_msgs::srv::ErrorRecovery::Response> res) {
        RCLCPP_INFO(get_logger(), "[sim] error_recovery: nothing to recover");
        res->success = true;
      });
}

}  // namespace franka_hardware
