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

#include "franka_hardware/sim/franka_mj_control_plugin.hpp"
#include "franka_hardware/sim/franka_mj_hardware_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/introspection.hpp>
#include <hardware_interface/resource_manager.hpp>
#include <hardware_interface/types/hardware_component_params.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rcl/arguments.h>
#include <rcl/error_handling.h>
#include <rcl/time.h>

namespace franka_hardware {

namespace {

const char* const kControllerManagerName = "controller_manager";

/// Resource manager whose hardware is loaded by this plugin, not by the controller manager.
class SimResourceManager : public hardware_interface::ResourceManager {
 public:
  using hardware_interface::ResourceManager::ResourceManager;

  /// Tells the controller manager that it does not have to load the hardware.
  void setInitialized() { components_are_loaded_and_initialized_ = true; }
};

/// Returns the parameter files that the MuJoCo server was started with.
std::vector<std::string> getParameterFiles(const rclcpp::Context::SharedPtr& context) {
  const auto* arguments = &context->get_rcl_context()->global_arguments;
  const int count = rcl_arguments_get_param_files_count(arguments);
  const auto allocator = rcl_get_default_allocator();
  char** files = nullptr;
  if (count <= 0 || rcl_arguments_get_param_files(arguments, allocator, &files) != RCL_RET_OK) {
    rcl_reset_error();
    return {};
  }
  std::vector<std::string> result(files, files + count);
  for (int i = 0; i < count; i++) {
    allocator.deallocate(files[i], allocator.state);
  }
  allocator.deallocate(files, allocator.state);
  return result;
}

}  // namespace

FrankaMjControlPlugin::~FrankaMjControlPlugin() {
  if (controller_manager_ != nullptr) {
    auto node = controller_manager_->get_node_base_interface();
    if (node->get_associated_with_executor_atomic().load()) {
      env_ptr_->RemoveNodeFromExecutor(node);
    }
  }
}

mujoco_ros::CallbackReturn FrankaMjControlPlugin::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  auto parameters = get_node()->get_node_parameters_interface();
  mujoco_ros::declare_parameter_if_not_declared(parameters, "namespace",
                                                rclcpp::ParameterValue(""));
  mujoco_ros::declare_parameter_if_not_declared(parameters, "robot_description_node",
                                                rclcpp::ParameterValue("robot_state_publisher"));
  mujoco_ros::declare_parameter_if_not_declared(parameters, "robot_description",
                                                rclcpp::ParameterValue("robot_description"));
  return mujoco_ros::CallbackReturn::SUCCESS;
}

bool FrankaMjControlPlugin::Load(const mjModel* model, mjData* data) {
  auto node = get_node();
  const auto logger = node->get_logger();

  std::string ns = node->get_parameter("namespace").as_string();
  if (ns.empty() || ns.front() != '/') {
    ns = "/" + ns;
  }
  const std::string prefix = ns.back() == '/' ? ns : ns + "/";
  const std::string description_node =
      prefix + node->get_parameter("robot_description_node").as_string();
  const std::string robot_description =
      getRobotDescription(description_node, node->get_parameter("robot_description").as_string());
  if (robot_description.empty()) {
    return false;
  }

  const std::string name = kControllerManagerName;
  // Normally created by the controller manager, but the hardware already registers its interfaces
  INITIALIZE_ROS2_CONTROL_INTROSPECTION_REGISTRY(node, prefix + name + "/introspection_data",
                                                 hardware_interface::DEFAULT_REGISTRY_KEY);

  arms_.clear();
  auto resource_manager = std::make_unique<SimResourceManager>(node->get_clock(), logger);
  try {
    hardware_loader_ =
        std::make_unique<pluginlib::ClassLoader<mujoco_ros::control::MujocoRosSystemInterface>>(
            "mujoco_ros_control", "mujoco_ros::control::MujocoRosSystemInterface");

    for (const auto& info :
         hardware_interface::parse_control_resources_from_urdf(robot_description)) {
      std::unique_ptr<mujoco_ros::control::MujocoRosSystemInterface> hardware(
          hardware_loader_->createUnmanagedInstance(info.hardware_plugin_name));
      unsigned int update_rate = 0;
      if (!hardware->initSim(node, info, model, data, update_rate)) {
        RCLCPP_FATAL(logger, "Could not initialize the simulated hardware '%s'", info.name.c_str());
        return false;
      }

      if (auto* arms = dynamic_cast<FrankaMjHardwareSystem*>(hardware.get())) {
        arms_.push_back(arms);
      }

      hardware_interface::HardwareComponentParams params;
      params.hardware_info = info;
      params.clock = node->get_clock();
      params.logger = logger;
      params.executor = env_ptr_->GetExecutorPtr();
      resource_manager->import_component(std::move(hardware), params);
    }
  } catch (const std::exception& ex) {
    RCLCPP_FATAL(logger, "Could not load the simulated hardware: %s", ex.what());
    return false;
  }
  // The controller manager activates the hardware when it starts
  resource_manager->setInitialized();

  // The controller manager uses the ROS clock, but updateClock() sets it instead of /clock.
  // Otherwise the periods of the controllers would depend on when the messages arrive, and the
  // controller manager would reject the first steps, which run before the first message.
  // The controller manager passes its arguments on to the controllers with a deprecation warning,
  // except for the ones that contain "robot_description", hence the name of the unused topic.
  std::vector<std::string> arguments{"--ros-args", "--remap", name + ":__node:=" + name, "--remap",
                                     name + ":/clock:=~/unused_clock_robot_description"};
  // This way, the controllers get their parameters without the --param-file of the spawner as well,
  // e.g. with rqt_controller_manager. The controller manager of the real robot does the same.
  for (const auto& file : getParameterFiles(node->get_node_base_interface()->get_context())) {
    arguments.insert(arguments.end(), {"--params-file", file});
  }
  auto options = rclcpp::NodeOptions()
                     .arguments(arguments)
                     .parameter_overrides({rclcpp::Parameter("use_sim_time", true)})
                     .allow_undeclared_parameters(true)
                     .automatically_declare_parameters_from_overrides(true);
  try {
    controller_manager_ = std::make_shared<controller_manager::ControllerManager>(
        std::move(resource_manager), env_ptr_->GetExecutorPtr(), name, ns, options);
  } catch (const std::exception& ex) {
    RCLCPP_FATAL(logger, "Could not create the controller manager: %s", ex.what());
    return false;
  }
  last_update_time_ = updateClock(data);
  env_ptr_->AddNodeToExecutor(controller_manager_->get_node_base_interface());
  return true;
}

void FrankaMjControlPlugin::Reset() {
  // The time of the simulation starts at zero again
  last_update_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  // The server has calculated the forces of the initial state already
  for (auto* arms : arms_) {
    arms->updateConstraintTorques();
  }
}

void FrankaMjControlPlugin::PassiveCallback(const mjModel* /*model*/, mjData* data) {
  const rclcpp::Time time = updateClock(data);
  period_ = std::max(time - last_update_time_, rclcpp::Duration(0, 0));
  last_update_time_ = time;
  controller_manager_->read(time, period_);
  controller_manager_->update(time, period_);
}

void FrankaMjControlPlugin::ControlCallback(const mjModel* /*model*/, mjData* /*data*/) {
  controller_manager_->write(last_update_time_, period_);
}

void FrankaMjControlPlugin::LastStageCallback(const mjModel* /*model*/, mjData* /*data*/) {
  for (auto* arms : arms_) {
    arms->updateConstraintTorques();
  }
}

rclcpp::Time FrankaMjControlPlugin::updateClock(const mjData* data) {
  // The controller manager takes a time of zero as "no clock received"
  const auto nanoseconds = std::max<int64_t>(std::llround(data->time * 1e9), 1);
  auto clock = controller_manager_->get_clock();
  std::lock_guard<std::mutex> guard(clock->get_clock_mutex());
  if (rcl_set_ros_time_override(clock->get_clock_handle(), nanoseconds) != RCL_RET_OK) {
    RCLCPP_ERROR_ONCE(get_node()->get_logger(),
                      "Could not set the clock of the controller manager");
    rcl_reset_error();
  }
  return rclcpp::Time(nanoseconds, RCL_ROS_TIME);
}

std::string FrankaMjControlPlugin::getRobotDescription(const std::string& node_name,
                                                       const std::string& parameter_name) {
  using namespace std::chrono_literals;  // NOLINT(google-build-using-namespace)

  const auto logger = get_node()->get_logger();
  // The node of this plugin is spun by the MuJoCo server in the background
  rclcpp::AsyncParametersClient client(get_node(), node_name);
  while (rclcpp::ok()) {
    if (!client.wait_for_service(2s)) {
      RCLCPP_INFO(logger, "Waiting for the node '%s'...", node_name.c_str());
      continue;
    }
    auto future = client.get_parameters({parameter_name});
    if (future.wait_for(5s) == std::future_status::ready) {
      const auto parameters = future.get();
      if (!parameters.empty() &&
          parameters.front().get_type() == rclcpp::ParameterType::PARAMETER_STRING &&
          !parameters.front().as_string().empty()) {
        return parameters.front().as_string();
      }
    }
    RCLCPP_INFO(logger, "Waiting for the parameter '%s' of the node '%s'...",
                parameter_name.c_str(), node_name.c_str());
    std::this_thread::sleep_for(500ms);
  }
  return {};
}

}  // namespace franka_hardware

PLUGINLIB_EXPORT_CLASS(franka_hardware::FrankaMjControlPlugin, mujoco_ros::MujocoPlugin)
