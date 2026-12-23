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

#include <functional>
#include <future>
#include <memory>
#include <string>
#include <thread>

#include <algorithm>
#include <cmath>
#include <franka/exception.h>
#include <franka/gripper.h>
#include <franka/gripper_state.h>
#include <control_msgs/action/gripper_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <franka_hardware/sim/gripper_sim_action_server.hpp>

namespace franka_gripper {
GripperSimActionServer::GripperSimActionServer(const rclcpp::NodeOptions& options, std::string robot_name)
    : Node(robot_name + "_gripper", options) {
  // Same node name as the real franka_gripper node (gripper.launch.py names it <arm_id>_gripper),
  // so the action names /<arm_id>_gripper/{grasp,move,homing,...} are identical in sim and real.
  // this->declare_parameter("robot_ip", std::string());
  // this->declare_parameter("default_grasp_epsilon.inner", k_default_grasp_epsilon);
  // this->declare_parameter("default_grasp_epsilon.outer", k_default_grasp_epsilon);
  // this->declare_parameter("default_speed", k_default_speed);
  // this->declare_parameter("joint_names", std::vector<std::string>());
  // this->declare_parameter("state_publish_rate", k_default_state_publish_rate);
  // this->declare_parameter("feedback_publish_rate", k_default_feedback_publish_rate);
  // std::string robot_ip;
  // if (!this->get_parameter<std::string>("robot_ip", robot_ip)) {
  //   RCLCPP_FATAL(this->get_logger(), "Parameter 'robot_ip' not set");
  //   throw std::invalid_argument("Parameter 'robot_ip' not set");
  // }
  /*
  state_publish_rate: 50  # [Hz]
    feedback_publish_rate: 30 # [Hz]
    default_speed: 0.1  # [m/s]
    default_grasp_epsilon:
      inner: 0.005 # [m]
      outer: 0.005 # [m]
  */

  this->default_speed_ = 0.1;
  this->default_epsilon_inner_ = 0.005;
  this->default_epsilon_outer_ = 0.005;
  this->cmd_rate_ = std::make_shared<rclcpp::Rate>(1.0/dt);
  this->joint_names_ = {robot_name + "_finger_joint1", robot_name + "_finger_joint2"};
  // if (!this->get_parameter("joint_names", this->joint_names_)) {
  //   RCLCPP_WARN(this->get_logger(), "Parameter 'joint_names' not set");
  //   this->joint_names_ = {"", ""};
  // }

  // if (this->joint_names_.size() != 2) {
  //   RCLCPP_FATAL(this->get_logger(),
  //                "Parameter 'joint_names' needs exactly two arguments, got %ld instead",
  //                this->joint_names_.size());
  //   throw std::invalid_argument("Parameter 'joint_names' has wrong number of arguments");
  // }

  const double kStatePublishRate = 50.0;
  const double kFeedbackPublishRate = 30.0;
  this->future_wait_timeout_ = rclcpp::WallRate(kFeedbackPublishRate).period();

  // RCLCPP_INFO(this->get_logger(), "Trying to establish a connection with the gripper");
  // try {
  //   this->gripper_ = std::make_unique<franka::Gripper>(robot_ip);
  // } catch (const franka::Exception& exception) {
  //   RCLCPP_FATAL(this->get_logger(), exception.what());
  //   throw exception;
  // }
  // RCLCPP_INFO(this->get_logger(), "Connected to gripper");
  const auto kHomingTask = Task::kHoming;
  this->stop_service_ =  // NOLINTNEXTLINE
      create_service<Trigger>("~/stop",
                              [this](std::shared_ptr<Trigger::Request> /*request*/,  // NOLINT
                                     std::shared_ptr<Trigger::Response> response) {  // NOLINT
                                return stopServiceCallback(std::move(response));     // NOLINT
                              });

  this->homing_server_ = rclcpp_action::create_server<Homing>(
      this, "~/homing",
      [this, kHomingTask](auto /*uuid*/, auto /*goal*/) { return handleGoal(kHomingTask); },
      [this, kHomingTask](const auto& /*goal_handle*/) { return handleCancel(kHomingTask); },
      [this](const auto& goal_handle) {
        return std::thread{[goal_handle, this]() { executeHoming(goal_handle); }}.detach();
      });
  const auto kMoveTask = Task::kMove;
  this->move_server_ = rclcpp_action::create_server<Move>(
      this, "~/move",
      [this, kMoveTask](auto /*uuid*/, auto /*goal*/) { return handleGoal(kMoveTask); },
      [this, kMoveTask](const auto& /*goal_handle*/) { return handleCancel(kMoveTask); },
      [this](const auto& goal_handle) {
        return std::thread{[goal_handle, this]() { executeMove(goal_handle); }}.detach();
      });

  const auto kGraspTask = Task::kGrasp;
  this->grasp_server_ = rclcpp_action::create_server<Grasp>(
      this, "~/grasp",
      [this, kGraspTask](auto /*uuid*/, auto /*goal*/) { return handleGoal(kGraspTask); },
      [this, kGraspTask](const auto& /*goal_handle*/) { return handleCancel(kGraspTask); },
      [this](const auto& goal_handle) {
        return std::thread{[goal_handle, this]() { executeGrasp(goal_handle); }}.detach();
      });

  const auto kGripperCommandTask = Task::kGripperCommand;
  this->gripper_command_server_ = rclcpp_action::create_server<GripperCommand>(
      this, "~/gripper_action",
      [this, kGripperCommandTask](auto /*uuid*/, auto /*goal*/) {
        return handleGoal(kGripperCommandTask);
      },
      [this, kGripperCommandTask](const auto& /*goal_handle*/) {
        return handleCancel(kGripperCommandTask);
      },
      [this](const auto& goal_handle) {
        return std::thread{[goal_handle, this]() { onExecuteGripperCommand(goal_handle); }}
            .detach();
      });

  this->joint_states_publisher_ =
      this->create_publisher<sensor_msgs::msg::JointState>("~/joint_states", 1);
  this->timer_ = this->create_wall_timer(rclcpp::WallRate(kStatePublishRate).period(),
                                         [this]() { return publishGripperState(); });
  RCLCPP_INFO(get_logger(), "Started gripper sim");
}

void GripperSimActionServer::initGripperPtrs(std::shared_ptr<GripperSimShared> states_ptr){
  gripper_states_ptr_ = states_ptr;
  current_gripper_state_ = getGripperState();
}

rclcpp_action::CancelResponse GripperSimActionServer::handleCancel(Task task) {
  RCLCPP_INFO(this->get_logger(), "Received request to handleCancel %s", getTaskName(task).c_str());
  is_canceled_ = true;
  return rclcpp_action::CancelResponse::ACCEPT;
}

rclcpp_action::GoalResponse GripperSimActionServer::handleGoal(Task task) {
  RCLCPP_INFO(this->get_logger(), "Received %s request", getTaskName(task).c_str());
  is_canceled_ = false;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void GripperSimActionServer::executeHoming(const std::shared_ptr<GoalHandleHoming>& goal_handle) {
  const auto kCommand = [this]() { return simGripperHoming(); };
  executeCommand(goal_handle, Task::kHoming, kCommand);
}
double GripperSimActionServer::currentWidth() const {
  return 2.0 * gripper_states_ptr_->finger_pos.load();
}

bool GripperSimActionServer::rampTo(double target, double speed, bool stop_on_contact){
  target = std::min(std::max(0.0, target), kMaxWidth);
  double cmd_width = currentWidth();
  const double v = speed <= 0.0 ? default_speed_ : speed;
  while(!is_canceled_ && std::abs(target - cmd_width) > 1e-6 && rclcpp::ok()){
    const double step = std::min(std::abs(target - cmd_width), v * dt);
    cmd_width += (target > cmd_width ? step : -step);
    gripper_states_ptr_->position_cmd = cmd_width / kWidthPerCtrl;
    cmd_rate_->sleep();
    if(stop_on_contact && (currentWidth() - cmd_width) > 0.003){
      return true;  // fingers blocked by an object
    }
  }
  return false;
}

bool GripperSimActionServer::simGripperHoming(){
  // homing: The gripper closes, then opens to the maximum width.
  gripper_states_ptr_->force_mode = false;
  is_grasped_ = false;
  rampTo(0.0, default_speed_, false);
  rampTo(kMaxWidth, default_speed_, false);
  return !is_canceled_;
}

void GripperSimActionServer::executeMove(const std::shared_ptr<GoalHandleMove>& goal_handle) {
  auto command = [goal_handle, this]() {
    const auto kGoal = goal_handle->get_goal();
    return simGripperMove(kGoal->width, kGoal->speed);
  };
  executeCommand(goal_handle, Task::kMove, command);
}
bool GripperSimActionServer::simGripperMove(double width, double speed){
  if(width < 0.0 || width > kMaxWidth){
    throw std::invalid_argument("Move: width out of range [0, 0.08]");
  }
  gripper_states_ptr_->position_cmd = currentWidth() / kWidthPerCtrl;
  gripper_states_ptr_->force_mode = false;
  is_grasped_ = false;
  rampTo(width, speed, false);
  // let the fingers settle (they follow the ramp with a small lag)
  for(int i = 0; i < 30 && std::abs(currentWidth() - width) > 0.002 && !is_canceled_; i++){
    cmd_rate_->sleep();
  }
  return !is_canceled_ && std::abs(currentWidth() - width) < 0.005;
}

void GripperSimActionServer::executeGrasp(const std::shared_ptr<GoalHandleGrasp>& goal_handle) {
  auto command = [goal_handle, this]() {
    const auto kGoal = goal_handle->get_goal();
    return simGripperGrasp(kGoal->width, kGoal->speed, kGoal->force, kGoal->epsilon.inner,
                           kGoal->epsilon.outer);
  };
  executeCommand(goal_handle, Task::kGrasp, command);
}
bool GripperSimActionServer::simGripperGrasp(double width, double speed, double force,
                                              double epsilon_inner, double epsilon_outer){
  // Mirrors franka::Gripper::grasp: close at `speed` until the fingers touch the object, then
  // squeeze with `force`. Success iff width - epsilon_inner <= measured width <= width + epsilon_outer.
  if(width < 0.0 || width > kMaxWidth || force < 0.0 || speed < 0.0){
    throw std::invalid_argument("Grasp: invalid width/speed/force");
  }
  force = std::min(force, kMaxForce);
  gripper_states_ptr_->position_cmd = currentWidth() / kWidthPerCtrl;
  gripper_states_ptr_->force_mode = false;
  is_grasped_ = false;
  // 1) close (or open) at `speed` with the position servo; on an object the fingers simply stall
  //    (the servo only pushes with ~1 N)
  const bool closing = width < currentWidth();
  rampTo(closing ? std::max(0.0, width - epsilon_inner - 0.005) : width, speed, false);
  // 2) wait until the fingers have stopped (max. 1 s)
  int still = 0;
  for (int i = 0; i < 100 && still < 5 && !is_canceled_; i++) {
    cmd_rate_->sleep();
    still = std::abs(gripper_states_ptr_->finger_vel.load()) < 2e-3 ? still + 1 : 0;
  }
  if(is_canceled_){ return false; }
  // 3) switch to force control and ramp the grasp force up (no impact on the object)
  gripper_states_ptr_->force = 0.0;
  gripper_states_ptr_->force_mode = true;
  const int ramp_steps = 20;  // 0.2 s
  for (int i = 1; i <= ramp_steps && !is_canceled_; i++) {
    gripper_states_ptr_->force = force * i / ramp_steps;
    cmd_rate_->sleep();
  }
  // settle under the full grasp force (0.2 s)
  for(int i = 0; i < 20 && !is_canceled_; i++){ cmd_rate_->sleep(); }
  const double w = currentWidth();
  const bool ok = (w >= width - epsilon_inner) && (w <= width + epsilon_outer);
  is_grasped_ = ok;
  RCLCPP_INFO(get_logger(), "Grasp: target %.4f m, measured %.4f m, force %.1f N -> %s", width, w,
              force, ok ? "grasped" : "outside epsilon");
  return ok;
}

void GripperSimActionServer::onExecuteGripperCommand(
    const std::shared_ptr<GoalHandleGripperCommand>& goal_handle) {
  const auto kGoal = goal_handle->get_goal();
  const double kTargetWidth = 2 * kGoal->command.position;

  std::unique_lock<std::mutex> guard(gripper_state_mutex_);
  constexpr double kSamePositionThreshold = 1e-4;
  auto result = std::make_shared<control_msgs::action::GripperCommand::Result>();
  const double kCurrentWidth = current_gripper_state_.width;
  if (kTargetWidth > current_gripper_state_.max_width || kTargetWidth < 0) {
    RCLCPP_ERROR(this->get_logger(),
                 "GripperServer: Commanding out of range width! max_width = %f command = %f",
                 current_gripper_state_.max_width, kTargetWidth);
    goal_handle->abort(result);
    return;
  }
  if (std::abs(kTargetWidth - kCurrentWidth) < kSamePositionThreshold) {
    result->effort = 0;
    result->position = kCurrentWidth;
    result->reached_goal = true;
    result->stalled = false;
    goal_handle->succeed(result);
    return;
  }
  guard.unlock();
  auto command = [kTargetWidth, kCurrentWidth, kGoal, this]() {
    if (kTargetWidth >= kCurrentWidth) {
      return simGripperMove(kTargetWidth, default_speed_);
    }
    return simGripperGrasp(kTargetWidth, default_speed_, kGoal->command.max_effort,
                           default_epsilon_inner_, default_epsilon_outer_);
  };

  executeGripperCommand(goal_handle, command);
}

void GripperSimActionServer::executeGripperCommand(
    const std::shared_ptr<GoalHandleGripperCommand>& goal_handle,
    const std::function<bool()>& command_handler) {
  const auto kTaskName = getTaskName(Task::kGripperCommand);
  RCLCPP_INFO(this->get_logger(), "Gripper %s...", kTaskName.c_str());

  auto command_execution_thread = [command_handler, this]() {
    auto result = std::make_shared<GripperCommand::Result>();
    try {
      result->reached_goal = command_handler();
    } catch (const std::exception& e) {
      result->reached_goal = false;
      RCLCPP_ERROR(this->get_logger(), e.what());
    }
    return result;
  };

  std::future<std::shared_ptr<typename GripperCommand ::Result>> result_future =
      std::async(std::launch::async, command_execution_thread);

  while (!resultIsReady(result_future, future_wait_timeout_) && rclcpp::ok()) {
    if (goal_handle->is_canceling()) {
      simGripperStop();
      auto result = result_future.get();
      RCLCPP_INFO(get_logger(), "Gripper %s canceled", kTaskName.c_str());
      goal_handle->canceled(result);
      return;
    }
    publishGripperCommandFeedback(goal_handle);
  }
  if (rclcpp::ok()) {
    const auto kResult = result_future.get();
    std::lock_guard<std::mutex> guard(gripper_state_mutex_);
    kResult->position = current_gripper_state_.width;
    kResult->effort = 0.;
    if (kResult->reached_goal) {
      RCLCPP_INFO(get_logger(), "Gripper %s succeeded", kTaskName.c_str());
      goal_handle->succeed(kResult);
    } else {
      RCLCPP_INFO(get_logger(), "Gripper %s failed", kTaskName.c_str());
      goal_handle->abort(kResult);
    }
  }
}

void GripperSimActionServer::stopServiceCallback(const std::shared_ptr<Trigger::Response>& response) {
  RCLCPP_INFO(this->get_logger(), "Stopping gripper_...");
  auto action_result = withResultGenerator<Homing>([this]() { return simGripperStop(); })();
  response->success = action_result->success;
  response->message = action_result->error;
  if (response->success) {
    RCLCPP_INFO(this->get_logger(), "Gripper stopped");
  } else {
    RCLCPP_INFO(this->get_logger(), "Gripper could not be stopped");
  }
  if (!response->message.empty()) {
    RCLCPP_ERROR(this->get_logger(), response->message.c_str());
  }
}

bool GripperSimActionServer::simGripperStop(){
  is_canceled_ = true;
  std::lock_guard<std::mutex> lock(gripper_state_mutex_);
  gripper_states_ptr_->force_mode = false;
  is_grasped_ = false;
  gripper_states_ptr_->position_cmd = currentWidth() / kWidthPerCtrl;
  return true;
}

franka::GripperState GripperSimActionServer::getGripperState(){
  // This doesn't need a mutex, since it doesn't modify current_gripper_state_
  franka::GripperState new_state;
  new_state.temperature = 0;
  new_state.time = franka::Duration(0); // time is honestly kinda useless?
  new_state.max_width = kMaxWidth;
  new_state.width = currentWidth();  // symmetric fingers
  new_state.is_grasped = is_grasped_;
  return new_state;
}

void GripperSimActionServer::publishGripperState() {
  std::lock_guard<std::mutex> lock(gripper_state_mutex_);
  try {
    current_gripper_state_ = getGripperState();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), e.what());
  }
  sensor_msgs::msg::JointState joint_states;
  joint_states.header.stamp = this->now();
  joint_states.name.push_back(this->joint_names_[0]);
  joint_states.name.push_back(this->joint_names_[1]);
  joint_states.position.push_back(current_gripper_state_.width / 2);
  joint_states.position.push_back(current_gripper_state_.width / 2);
  joint_states.velocity.push_back(gripper_states_ptr_->finger_vel.load());
  joint_states.velocity.push_back(gripper_states_ptr_->finger_vel.load());
  joint_states.effort.push_back(0.0);
  joint_states.effort.push_back(0.0);
  joint_states_publisher_->publish(joint_states);
}

void GripperSimActionServer::publishGripperCommandFeedback(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<GripperCommand>>& goal_handle) {
  auto gripper_feedback = std::make_shared<GripperCommand::Feedback>();
  std::lock_guard<std::mutex> lock(gripper_state_mutex_);
  gripper_feedback->position = current_gripper_state_.width;
  gripper_feedback->effort = 0.;
  goal_handle->publish_feedback(gripper_feedback);
}
}  // namespace franka_gripper

RCLCPP_COMPONENTS_REGISTER_NODE(franka_gripper::GripperSimActionServer)  // NOLINT