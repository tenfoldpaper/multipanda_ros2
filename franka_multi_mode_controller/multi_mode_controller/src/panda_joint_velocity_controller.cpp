#include <multi_mode_controller/controllers/panda_joint_velocity_controller.h>

#include <cmath>

#include <multi_mode_controller/utils/controller_factory.h>
#include <multi_mode_controller/utils/robot_limits.h>

using namespace panda_controllers;
using Vector7d = Eigen::Matrix<double, 7, 1>;
using Pose = PandaJointImpedanceControllerPose;
using Params = double;
using GoalMsg = multi_mode_control_msgs::msg::VelocityGoal;
using ConfigRequest = multi_mode_control_msgs::srv::SetJointImpedance::Request;
using ConfigResponse = multi_mode_control_msgs::srv::SetJointImpedance::Response;
using Controller = PandaJointVelocityController;

static auto registration = ControllerFactory::registerClass<Controller>(
    "panda_joint_velocity_controller");

bool Controller::initImpl(const std::vector<RobotData*>& /*robot_data*/,
                          rclcpp_lifecycle::LifecycleNode::SharedPtr& node, std::string /*name*/,
                          std::string resource) {
  RCLCPP_INFO(node->get_logger(), "panda_joint_velocity_controller: Using the limits of the robot "
              "type %s for %s.", robot_limits::current().robot_type.c_str(), resource.c_str());
  return true;
}

bool Controller::desiredPoseCallbackImpl(Pose& p_d,
                                         const Pose& p,
                                         const GoalMsg& msg) {
  const auto& limits = robot_limits::current();
  const int i = limits.findTooFastJoint(p.q, Vector7d(msg.qd.data()));
  if (i >= 0) {
    RCLCPP_WARN_THROTTLE(this->node_->get_logger(),
        *this->node_->get_clock(), 1000,
        "panda_joint_velocity_controller: Discarding velocity that exceeds "
        "robot limits in joint %i (%f rad/s allowed at the current position: %f)", i+1,
        msg.qd.data()[i], limits.maxSpeed(i, p.q[i], msg.qd.data()[i] > 0));
    return false;
  }
  // Assuming 1kHz
  p_d.q = getDesiredPose().q + 0.001 * Vector7d(msg.qd.data());
  p_d.qD = Vector7d(msg.qd.data());
  for (int i=0;i<7;++i) {
    if (std::abs(p_d.q[i]+this->getOffset().q[i]-p.q[i]) > 0.1) {
      auto& clk = *this->node_->get_clock();
      RCLCPP_WARN_THROTTLE(this->node_->get_logger(), clk, 1000, "panda_joint_velocity_controller: Discarding "
          "target pose that ran too far away from current pose (%f rad, allowed "
          "maximum is 0.1 rad) in joint %i.",
          std::abs(p_d.q[i]+this->getOffset().q[i]-p.q[i]), i+1);
      return false;
    }
  }
  p_d.qD = Vector7d(msg.qd.data());
  return true;
}

bool Controller::setParametersCallbackImpl(Params& p_d, const Params& p,
    const ConfigRequest::SharedPtr& request, const ConfigResponse::SharedPtr& response) {
  p_d = request->stiffness_scale;
  return true;
}
