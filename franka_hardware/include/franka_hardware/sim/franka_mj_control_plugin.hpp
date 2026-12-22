// Copyright (c) 2021 Franka Emika GmbH
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <memory>
#include <string>
#include <vector>

#include <controller_manager/controller_manager.hpp>
#include <mujoco_ros/ros_two/plugin_utils.hpp>
#include <mujoco_ros_control/ros_two/mujoco_ros_system_interface.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>

namespace franka_hardware {

class FrankaMjHardwareSystem;

/**
 * Runs the ros2_control controller manager inside the MuJoCo server.
 *
 * Replaces mujoco_ros_control/MujocoRosControlPlugin, which does not work with the controller
 * manager of ROS 2 Jazzy (as of mujoco_ros_pkgs 2.2.0):
 *  - It passes times of the steady clock to the controller manager, which compares them with the ROS
 *    clock. This throws an exception in the first simulation step.
 *  - It does not mark the hardware as loaded, so the controller manager loads it again and fails.
 *
 * It takes the same parameters and loads the same hardware plugins
 * (mujoco_ros::control::MujocoRosSystemInterface).
 */
class FrankaMjControlPlugin : public mujoco_ros::MujocoPlugin {
 public:
  ~FrankaMjControlPlugin() override;

  mujoco_ros::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;

 protected:
  bool Load(const mjModel* model, mjData* data) override;
  void Reset() override;
  /// Reads the state of the simulation and updates the controllers.
  void PassiveCallback(const mjModel* model, mjData* data) override;
  /// Writes the commands of the controllers to the simulation.
  void ControlCallback(const mjModel* model, mjData* data) override;
  /// Stores the forces of the finished simulation step for the next state.
  void LastStageCallback(const mjModel* model, mjData* data) override;

 private:
  /// Waits for the robot_state_publisher and returns its robot description. Empty on shutdown.
  std::string getRobotDescription(const std::string& node_name, const std::string& parameter_name);
  /// Sets the clock of the controller manager to the simulation time and returns this time.
  rclcpp::Time updateClock(const mjData* data);

  // Declared first, because the hardware has to be destroyed before its library is unloaded
  std::unique_ptr<pluginlib::ClassLoader<mujoco_ros::control::MujocoRosSystemInterface>>
      hardware_loader_;
  std::shared_ptr<controller_manager::ControllerManager> controller_manager_;
  std::vector<FrankaMjHardwareSystem*> arms_;  // owned by the controller manager
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Duration period_{0, 0};
};

}  // namespace franka_hardware
