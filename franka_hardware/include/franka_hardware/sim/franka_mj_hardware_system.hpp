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

#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <boost/thread.hpp>
#include <mujoco/mujoco.h>


#include <mujoco_ros_control/ros_two/mujoco_ros_system_interface.hpp>
#include "franka_hardware/common/franka_executor.hpp"
#include "franka_hardware/common/control_mode.h"
#include "franka_hardware/common/helper_functions.hpp"
#include "franka_hardware/sim/robot_sim.hpp"
#include "franka_hardware/sim/gripper_sim_action_server.hpp"
#include "franka_hardware/sim/sim_service_servers.hpp"
#include "franka_msgs/msg/pose_stamped_array.hpp"

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace franka_hardware {
  
void set_torque_control(const mjModel* m,int actuator_no,int flag);

void set_position_servo(const mjModel* m,int actuator_no,double kp);

void set_velocity_servo(const mjModel* m,int actuator_no,double kv);

struct ObjectContainer{
  std::string obj_name_;
  int obj_body_index_;
  int obj_mocap_index_;
  int obj_jnt_adr_;
  int obj_jnt_num_;
  int obj_jnt_type_;
  std::array<double, 3> obj_position_;
  std::array<double, 4> obj_orientation_;
};

struct ArmContainer {
  std::string robot_name_;
  std::shared_ptr<RobotSim> robot_;
  franka::RobotState hw_franka_robot_state_;

  std::array<double, 7> hw_commands_joint_effort_{0, 0, 0, 0, 0, 0, 0};
  std::array<double, 7> hw_commands_joint_position_{0, 0, 0, 0, 0, 0, 0};
  std::array<double, 7> hw_commands_joint_velocity_{0, 0, 0, 0, 0, 0, 0};

  // States
  ControlMode control_mode_ = ControlMode::None;
  std::array<double, 7> hw_positions_{0, 0, 0, 0, 0, 0, 0};
  std::array<double, 7> hw_velocities_{0, 0, 0, 0, 0, 0, 0};
  std::array<double, 7> hw_efforts_{0, 0, 0, 0, 0, 0, 0};
  std::array<double, 6> hw_external_wrench_{0, 0, 0, 0, 0, 0};  // K_F_ext_hat_K
  bool switch_cm_ = false;

  // Gripper actuator parameters of the MuJoCo model (position mode), restored after a force grasp
  double gripper_gain_ = 0;
  std::array<double, 3> gripper_bias_{0, 0, 0};

  // Same services as on the real robot (set_load, collision behavior, error recovery)
  std::shared_ptr<FrankaSimParamServiceServer> param_service_node_;
  std::shared_ptr<FrankaSimErrorRecoveryServiceServer> error_recovery_service_node_;
};

class FrankaMjHardwareSystem : public mujoco_ros::control::MujocoRosSystemInterface {
 public:
  hardware_interface::return_type prepare_command_mode_switch(
      const std::vector<std::string>& start_interfaces,
      const std::vector<std::string>& stop_interfaces) override;
  hardware_interface::return_type perform_command_mode_switch(
      const std::vector<std::string>& start_interfaces,
      const std::vector<std::string>& stop_interfaces) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::return_type read(const rclcpp::Time& time,
                                       const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time,
                                        const rclcpp::Duration& period) override;
  
  bool initSim(
    rclcpp_lifecycle::LifecycleNode::SharedPtr & model_nh,
    const hardware_interface::HardwareInfo & hardware_info,
    const mjModel* m,
    mjData* d,
    unsigned int & update_rate) override;

  /// \brief Has to be called after each simulation step, see RobotSim::updateConstraintTorques.
  void updateConstraintTorques();

  const size_t kNumberOfJoints = 7;
  size_t robot_count_;

 private:
  std::shared_ptr<FrankaExecutor> executor_;
  rclcpp::TimerBase::SharedPtr pub_timer_;
  rclcpp::Node::SharedPtr pub_node_;
  
  std::map<std::string, ArmContainer> arms_;
  std::map<std::string, franka::RobotState*> state_pointers_;
  std::map<std::string, ModelBase*> model_pointers_;
  std::map<std::string, std::shared_ptr<franka_gripper::GripperSimActionServer>> gripper_nodes_;
  std::map<std::string, std::shared_ptr<franka_gripper::GripperSimShared>> gripper_states_ptrs_;

  /// \brief last time the write method was called.
  rclcpp::Time last_update_sim_time_mj_;

  /// \brief state interfaces that will be exported to the Resource Manager
  std::vector<hardware_interface::StateInterface> state_interfaces_;

  /// \brief command interfaces that will be exported to the Resource Manager
  std::vector<hardware_interface::CommandInterface> command_interfaces_;

  /// \brief Mujoco data pointer
  mjData* d_;
  const mjModel* m_;

  /// \brief controller update rate
  unsigned int * update_rate_;
  

  rclcpp::Clock clock_;
  static rclcpp::Logger getLogger();

  /// \brief Checks the optional force/torque sensors, which are the same as those of the real robot.
  bool checkSensors();

  /// \brief Finds the arm that a <sensor> of the URDF belongs to, which is named <arm>_<suffix>.
  /// \return nullptr if there is no such arm.
  ArmContainer* getSensorArm(const std::string& sensor_name);

  /// \brief Applies the command of the gripper server to the gripper actuator.
  void writeGripper(ArmContainer& arm);

  /// \brief Completes the state with the values that depend on the commands of the controllers.
  static void setDesiredState(ArmContainer& arm);

  // Same names as semantic_components::ForceTorqueSensor, in the order of K_F_ext_hat_K
  const std::array<std::string, 6> external_wrench_names{"force.x","force.y","force.z","torque.x","torque.y","torque.z"};

  const std::string k_robot_state_interface_name{"robot_state"};
  const std::string k_robot_model_interface_name{"robot_model"};
};
}  // namespace franka_hardware
