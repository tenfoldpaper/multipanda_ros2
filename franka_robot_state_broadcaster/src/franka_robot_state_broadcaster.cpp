#include "franka_robot_state_broadcaster/franka_robot_state_broadcaster.hpp"

#include <stddef.h>
#include <algorithm>
#include <array>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>

#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/event_handler.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rcpputils/split.hpp"
#include "rcutils/logging_macros.h"
#include "std_msgs/msg/header.hpp"

namespace franka_robot_state_broadcaster {

namespace {

constexpr size_t kNumberOfJoints = 7;

/// @param[in] transform vectorized 4x4 pose matrix, column-major.
void to_message(const std::array<double, 16>& transform, geometry_msgs::msg::Pose& message) {
  const Eigen::Map<const Eigen::Matrix4d> matrix(transform.data());
  const Eigen::Quaterniond orientation =
      Eigen::Quaterniond(matrix.topLeftCorner<3, 3>()).normalized();
  message.position.x = matrix(0, 3);
  message.position.y = matrix(1, 3);
  message.position.z = matrix(2, 3);
  message.orientation.x = orientation.x();
  message.orientation.y = orientation.y();
  message.orientation.z = orientation.z();
  message.orientation.w = orientation.w();
}

/// Fills a Twist or a Wrench from [x, y, z, rx, ry, rz].
void to_message(const std::array<double, 6>& values,
                geometry_msgs::msg::Vector3& translational,
                geometry_msgs::msg::Vector3& rotational) {
  translational.x = values[0];
  translational.y = values[1];
  translational.z = values[2];
  rotational.x = values[3];
  rotational.y = values[4];
  rotational.z = values[5];
}

/// The target has been resized before, so that this does not allocate memory in the control loop.
void to_message(const std::array<double, kNumberOfJoints>& values, std::vector<double>& target) {
  std::copy(values.begin(), values.end(), target.begin());
}

}  // namespace

controller_interface::CallbackReturn FrankaRobotStateBroadcaster::on_init() {
  try {
    auto_declare<std::string>("arm_id", "panda");
    auto_declare<int>("frequency", 30);
    auto_declare<bool>("publish_standard_topics", true);
    auto_declare<std::string>("stiffness_frame_id", "");

  } catch (const std::exception& e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn FrankaRobotStateBroadcaster::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  arm_id = get_node()->get_parameter("arm_id").as_string();
  frequency = get_node()->get_parameter("frequency").as_int();
  last_pub_ = get_node()->now();
  franka_robot_state = std::make_unique<franka_semantic_components::FrankaRobotState>(
      franka_semantic_components::FrankaRobotState(arm_id + "/" + state_interface_name, arm_id));

  try {
    franka_state_publisher = get_node()->create_publisher<franka_msgs::msg::FrankaState>(
        "~/" + state_interface_name, rclcpp::SystemDefaultsQoS());
    realtime_franka_state_publisher =
        std::make_shared<realtime_tools::RealtimePublisher<franka_msgs::msg::FrankaState>>(
            franka_state_publisher);
    standard_topics_enabled = get_node()->get_parameter("publish_standard_topics").as_bool();
    if (standard_topics_enabled) {
      create_standard_topics();
    }
  } catch (const std::exception& e) {
    fprintf(stderr,
            "Exception thrown during publisher creation at configure stage with message : %s \n",
            e.what());
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_node()->get_logger(), "%s franka state broadcaster configuration successful", arm_id.c_str());
  return CallbackReturn::SUCCESS;
}


void FrankaRobotStateBroadcaster::create_standard_topics() {
  auto& node = *get_node();
  current_pose.create(node, "~/current_pose");
  last_desired_pose.create(node, "~/last_desired_pose");
  desired_end_effector_twist.create(node, "~/desired_end_effector_twist");
  external_wrench_in_stiffness_frame.create(node, "~/external_wrench_in_stiffness_frame");
  external_wrench_in_base_frame.create(node, "~/external_wrench_in_base_frame");
  measured_joint_states.create(node, "~/measured_joint_states");
  desired_joint_states.create(node, "~/desired_joint_states");
  external_joint_torques.create(node, "~/external_joint_torques");

  const std::string base_frame = arm_id + "_link0";
  std::string stiffness_frame = node.get_parameter("stiffness_frame_id").as_string();
  if (stiffness_frame.empty()) {
    // Without further configuration of the robot, the stiffness frame is the end effector frame
    const std::string hand_frame = arm_id + "_hand_tcp";
    const bool has_hand = get_robot_description().find("\"" + hand_frame + "\"") != std::string::npos;
    stiffness_frame = has_hand ? hand_frame : arm_id + "_link8";
  }

  current_pose.message.header.frame_id = base_frame;
  last_desired_pose.message.header.frame_id = base_frame;
  desired_end_effector_twist.message.header.frame_id = base_frame;
  external_wrench_in_base_frame.message.header.frame_id = base_frame;
  external_wrench_in_stiffness_frame.message.header.frame_id = stiffness_frame;

  for (auto* message : {&measured_joint_states.message, &desired_joint_states.message,
                        &external_joint_torques.message}) {
    message->header.frame_id = base_frame;
    message->name.clear();
    for (size_t i = 1; i <= kNumberOfJoints; i++) {
      message->name.push_back(arm_id + "_joint" + std::to_string(i));
    }
    message->effort.resize(kNumberOfJoints);
  }
  for (auto* message : {&measured_joint_states.message, &desired_joint_states.message}) {
    message->position.resize(kNumberOfJoints);
    message->velocity.resize(kNumberOfJoints);
  }
}

void FrankaRobotStateBroadcaster::publish_standard_topics(const rclcpp::Time& time) {
  const franka::RobotState* state = franka_robot_state->get_robot_state_ptr();
  if (state == nullptr) {
    return;
  }
  to_message(state->O_T_EE, current_pose.message.pose);
  to_message(state->O_T_EE_d, last_desired_pose.message.pose);

  auto& twist = desired_end_effector_twist.message.twist;
  to_message(state->O_dP_EE_d, twist.linear, twist.angular);
  auto& stiffness_wrench = external_wrench_in_stiffness_frame.message.wrench;
  to_message(state->K_F_ext_hat_K, stiffness_wrench.force, stiffness_wrench.torque);
  auto& base_wrench = external_wrench_in_base_frame.message.wrench;
  to_message(state->O_F_ext_hat_K, base_wrench.force, base_wrench.torque);

  to_message(state->q, measured_joint_states.message.position);
  to_message(state->dq, measured_joint_states.message.velocity);
  to_message(state->tau_J, measured_joint_states.message.effort);
  to_message(state->q_d, desired_joint_states.message.position);
  to_message(state->dq_d, desired_joint_states.message.velocity);
  to_message(state->tau_J_d, desired_joint_states.message.effort);
  to_message(state->tau_ext_hat_filtered, external_joint_torques.message.effort);

  current_pose.publish(time);
  last_desired_pose.publish(time);
  desired_end_effector_twist.publish(time);
  external_wrench_in_stiffness_frame.publish(time);
  external_wrench_in_base_frame.publish(time);
  measured_joint_states.publish(time);
  desired_joint_states.publish(time);
  external_joint_torques.publish(time);
}

controller_interface::CallbackReturn FrankaRobotStateBroadcaster::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  franka_robot_state->assign_loaned_state_interfaces(state_interfaces_);
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn FrankaRobotStateBroadcaster::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  franka_robot_state->release_interfaces();
  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
FrankaRobotStateBroadcaster::command_interface_configuration() const {
  return controller_interface::InterfaceConfiguration{
      controller_interface::interface_configuration_type::NONE};
}

controller_interface::InterfaceConfiguration
FrankaRobotStateBroadcaster::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration state_interfaces_config;
  state_interfaces_config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  state_interfaces_config.names = franka_robot_state->get_state_interface_names();
  return state_interfaces_config;
}

controller_interface::return_type FrankaRobotStateBroadcaster::update(
    const rclcpp::Time& time,
    const rclcpp::Duration& /*period*/) {
  if (time.nanoseconds() - last_pub_.nanoseconds() < 1'000'000'000 / frequency) {
    return controller_interface::return_type::OK;
  }
  if (realtime_franka_state_publisher && realtime_franka_state_publisher->trylock()) {
    realtime_franka_state_publisher->msg_.header.stamp = time;

    if (!franka_robot_state->get_values_as_message(realtime_franka_state_publisher->msg_)) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Failed to get franka state via franka state interface.");
      realtime_franka_state_publisher->unlock();
      return controller_interface::return_type::ERROR;
    }
    realtime_franka_state_publisher->unlockAndPublish();
    // Use the simulation/hardware update time for consistent timebase comparison
    last_pub_ = time;

    if (standard_topics_enabled) {
      publish_standard_topics(time);
    }
  }
  // Note: If trylock() fails because the background publishing thread is currently
  // serializing or sending a message, skip this 1ms cycle and return OK.
  // Lock contention is normal in non-blocking realtime publishing and not a fatal controller error.

  return controller_interface::return_type::OK;
}

} // namespace franka_state_broadcaster

#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_robot_state_broadcaster::FrankaRobotStateBroadcaster,
                       controller_interface::ControllerInterface)