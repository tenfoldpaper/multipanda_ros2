#include "franka_hardware/real/robot.hpp"

#include <cmath>
#include <stdexcept>

#include <Eigen/Dense>
#include <rclcpp/logging.hpp>

namespace franka_hardware {

namespace {

constexpr double kPeriod = 1e-3;   // [s] robot control period
constexpr double kDamping = 0.5;   // [Nms/rad]
constexpr std::array<double, 7> kInertia{1, 1, 1, 1, 0.5, 0.5, 0.3};  // [kgm^2]
constexpr std::array<double, 7> kStartPosition{0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4};

Eigen::Matrix4d toMatrix(const std::array<double, 16>& transform) {
  return Eigen::Map<const Eigen::Matrix4d>(transform.data());
}

/// Poses of joint 1 to 7 and the flange in the base frame, from the Craig DH parameters of the Panda
std::array<Eigen::Matrix4d, 8> forwardKinematics(const std::array<double, 7>& q) {
  constexpr std::array<double, 7> a{0, 0, 0, 0.0825, -0.0825, 0, 0.088};
  constexpr std::array<double, 7> d{0.333, 0, 0.316, 0, 0.384, 0, 0};
  constexpr std::array<double, 7> alpha{0, -M_PI_2, M_PI_2, M_PI_2, -M_PI_2, M_PI_2, M_PI_2};
  std::array<Eigen::Matrix4d, 8> poses;
  Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
  for (size_t i = 0; i < q.size(); i++) {
    const double c = std::cos(q[i]), s = std::sin(q[i]);
    const double ca = std::cos(alpha[i]), sa = std::sin(alpha[i]);
    Eigen::Matrix4d joint;
    joint << c, -s, 0, a[i],                   //
        s * ca, c * ca, -sa, -d[i] * sa,       //
        s * sa, c * sa, ca, d[i] * ca,         //
        0, 0, 0, 1;
    pose = pose * joint;
    poses[i] = pose;
  }
  Eigen::Matrix4d flange = Eigen::Matrix4d::Identity();
  flange(2, 3) = 0.107;
  poses[7] = pose * flange;
  return poses;
}

class FakeModel : public ModelBase {
  std::array<double, 16> poseImpl(franka::Frame frame, const std::array<double, 7>& q,
                                  const std::array<double, 16>& F_T_EE,
                                  const std::array<double, 16>& EE_T_K) const override {
    const auto poses = forwardKinematics(q);
    const auto index = static_cast<size_t>(frame);
    Eigen::Matrix4d pose = index < poses.size() ? poses[index] : poses[7] * toMatrix(F_T_EE);
    if (frame == franka::Frame::kStiffness) {
      pose = pose * toMatrix(EE_T_K);
    }
    std::array<double, 16> result;
    Eigen::Map<Eigen::Matrix4d>(result.data()) = pose;
    return result;
  }

  std::array<double, 42> zeroJacobianImpl(franka::Frame frame, const std::array<double, 7>& q,
                                          const std::array<double, 16>& F_T_EE,
                                          const std::array<double, 16>& EE_T_K) const override {
    const auto poses = forwardKinematics(q);
    const Eigen::Vector3d position =
        toMatrix(poseImpl(frame, q, F_T_EE, EE_T_K)).block<3, 1>(0, 3);
    std::array<double, 42> result;
    Eigen::Map<Eigen::Matrix<double, 6, 7>> jacobian(result.data());
    for (int i = 0; i < 7; i++) {
      const Eigen::Vector3d axis = poses[i].block<3, 1>(0, 2);
      const Eigen::Vector3d origin = poses[i].block<3, 1>(0, 3);
      jacobian.block<3, 1>(0, i) = axis.cross(position - origin);
      jacobian.block<3, 1>(3, i) = axis;
    }
    return result;
  }

  std::array<double, 42> bodyJacobianImpl(franka::Frame frame, const std::array<double, 7>& q,
                                          const std::array<double, 16>& F_T_EE,
                                          const std::array<double, 16>& EE_T_K) const override {
    const Eigen::Matrix3d rotation =
        toMatrix(poseImpl(frame, q, F_T_EE, EE_T_K)).topLeftCorner<3, 3>().transpose();
    auto result = zeroJacobianImpl(frame, q, F_T_EE, EE_T_K);
    Eigen::Map<Eigen::Matrix<double, 6, 7>> jacobian(result.data());
    jacobian.topRows<3>() = (rotation * jacobian.topRows<3>()).eval();
    jacobian.bottomRows<3>() = (rotation * jacobian.bottomRows<3>()).eval();
    return result;
  }

  std::array<double, 49> massImpl(const std::array<double, 7>&, const std::array<double, 9>&,
                                  double, const std::array<double, 3>&) const noexcept override {
    std::array<double, 49> mass{};
    for (size_t i = 0; i < kInertia.size(); i++) {
      mass[i * 8] = kInertia[i];
    }
    return mass;
  }

  std::array<double, 7> coriolisImpl(const std::array<double, 7>&, const std::array<double, 7>&,
                                     const std::array<double, 9>&, double,
                                     const std::array<double, 3>&) const noexcept override {
    return {};
  }

  std::array<double, 7> gravityImpl(const std::array<double, 7>&, double,
                                    const std::array<double, 3>&,
                                    const std::array<double, 3>&) const noexcept override {
    return {};
  }
};

}  // namespace

Robot::Robot(const std::string& robot_ip, const rclcpp::Logger& /*logger*/)
    : model_(std::make_unique<FakeModel>()) {
  const double number = std::stod(robot_ip);
  state_.K_F_ext_hat_K = {number, 2 * number, 3 * number, 0.1 * number, 0.2 * number, 0.3 * number};
  state_.O_F_ext_hat_K = {4 * number,   5 * number,   6 * number,
                          0.4 * number, 0.5 * number, 0.6 * number};
  state_.tau_ext_hat_filtered = {1, 2, 3, 4, 5, 6, 7};
  state_.O_dP_EE_d = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  state_.q = kStartPosition;
  state_.q_d = kStartPosition;
  Eigen::Map<Eigen::Matrix4d>(state_.F_T_EE.data()).setIdentity();
  Eigen::Map<Eigen::Matrix4d>(state_.EE_T_K.data()).setIdentity();
  state_.robot_mode = franka::RobotMode::kIdle;
  read();
}

void Robot::start(ControlMode loop) {
  // libfranka throws an exception if a second loop is started
  if (!stopped_) {
    throw std::logic_error("A control loop is running already");
  }
  loop_ = loop;
  stopped_ = false;
}

void Robot::stopRobot() {
  std::lock_guard<std::mutex> lock(state_mutex_);
  stopped_ = true;
  loop_ = ControlMode::None;
  state_.dq = {};
  state_.dq_d = {};
}

franka::RobotState Robot::read() {
  std::lock_guard<std::mutex> lock(state_mutex_);
  state_.O_T_EE = model_->pose(franka::Frame::kEndEffector, state_);
  state_.O_T_EE_d = state_.O_T_EE;
  state_.O_T_EE_c = state_.O_T_EE;
  return state_;
}

void Robot::write(const std::array<double, 7>& efforts,
                  const std::array<double, 7>& joint_positions,
                  const std::array<double, 7>& joint_velocities,
                  const std::array<double, 16>& /*cartesian_positions*/,
                  const std::array<double, 6>& /*cartesian_velocities*/,
                  double /*period*/) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  for (size_t i = 0; i < 7; i++) {
    switch (loop_.load()) {
      case ControlMode::JointTorque:
        state_.tau_J[i] = efforts[i];
        state_.tau_J_d[i] = efforts[i];
        state_.dq[i] += kPeriod * (efforts[i] - kDamping * state_.dq[i]) / kInertia[i];
        break;
      case ControlMode::JointPosition:
        state_.dq[i] = (joint_positions[i] - state_.q[i]) / kPeriod;
        break;
      case ControlMode::JointVelocity:
        state_.dq[i] = joint_velocities[i];
        break;
      default:  // Cartesian commands are accepted, but the robot does not move
        state_.dq[i] = 0;
        break;
    }
    state_.q[i] += kPeriod * state_.dq[i];
    state_.q_d[i] = state_.q[i];
    state_.dq_d[i] = state_.dq[i];
  }
}

}  // namespace franka_hardware
