// Sim/real parity checks for the MuJoCo hardware layer (RobotSim / ModelSim).
//
// Loads franka_description/mujoco/franka/mj_dual.xml (two arms, bases at y = +-0.26 m) and checks
// that the simulated robot state follows libfranka's definitions:
//  - zero/body Jacobians match finite differences of the EE pose (also for an arm whose base is
//    not at the world origin),
//  - external torques/wrenches use libfranka's sign (forces applied BY the robot are positive),
//  - joint friction (frictionloss) and joint-limit forces are not reported as external,
//  - O_T_EE is the TCP (ee_site) and F_T_EE the flange->TCP transform (0.1034 m),
//  - m_ee is the hand + fingers mass,
//  - a load configured with set_load gets its gravity compensated like on the robot.

#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <array>
#include <cmath>
#include <memory>
#include <string>

#include <mujoco/mujoco.h>

#include "franka_hardware/sim/robot_sim.hpp"

using franka_hardware::RobotSim;

namespace {

constexpr std::array<double, 7> kQ0{0.1, -0.6, 0.2, -2.2, 0.15, 1.8, 0.6};

class SimParity : public ::testing::Test {
 protected:
  void SetUp() override {
    const std::string path = ament_index_cpp::get_package_share_directory("franka_description") +
                             "/mujoco/franka/mj_dual.xml";
    char err[1000] = "";
    m_ = mj_loadXML(path.c_str(), nullptr, err, sizeof(err));
    ASSERT_NE(m_, nullptr) << err;
    d_ = mj_makeData(m_);
    // Like FrankaMjHardwareSystem::initSim: only the torque motors are active.
    for (int a = 0; a < m_->nu; a++) {
      const std::string name = mj_id2name(m_, mjOBJ_ACTUATOR, a);
      if (name.find("_act_pos") != std::string::npos ||
          name.find("_act_vel") != std::string::npos) {
        m_->actuator_gainprm[mjNGAIN * a] = 0;
        m_->actuator_biasprm[mjNBIAS * a + 1] = 0;
        m_->actuator_biasprm[mjNBIAS * a + 2] = 0;
      }
    }
    for (const std::string arm : {"mj_left", "mj_right"}) {
      std::string name = arm;
      auto robot = std::make_unique<RobotSim>(name, true);
      robot->attachModel(m_, d_);
      ASSERT_TRUE(robot->populateIndices());
      for (int j = 0; j < 7; j++) {
        const std::string jn = arm + "_joint" + std::to_string(j + 1);
        d_->qpos[m_->jnt_qposadr[mj_name2id(m_, mjOBJ_JOINT, jn.c_str())]] = kQ0[j];
      }
      if (arm == "mj_left") {
        left_ = std::move(robot);
      } else {
        right_ = std::move(robot);
      }
    }
    forward();
  }
  // like the simulation: forward dynamics, then the post-step hook of the hardware interface
  void forward() {
    mj_forward(m_, d_);
    left_->updateConstraintTorques();
    right_->updateConstraintTorques();
  }
  void TearDown() override {
    mj_deleteData(d_);
    mj_deleteModel(m_);
  }

  int dofOf(const std::string& joint) const {
    return m_->jnt_dofadr[mj_name2id(m_, mjOBJ_JOINT, joint.c_str())];
  }
  int qposOf(const std::string& joint) const {
    return m_->jnt_qposadr[mj_name2id(m_, mjOBJ_JOINT, joint.c_str())];
  }

  mjModel* m_ = nullptr;
  mjData* d_ = nullptr;
  std::unique_ptr<RobotSim> left_;
  std::unique_ptr<RobotSim> right_;
};

// column-major 4x4 helpers
double T(const std::array<double, 16>& t, int r, int c) {
  return t[c * 4 + r];
}
double J(const std::array<double, 42>& j, int r, int c) {
  return j[c * 6 + r];
}

}  // namespace

TEST_F(SimParity, ZeroAndBodyJacobianMatchFiniteDifferences) {
  for (RobotSim* robot : {left_.get(), right_.get()}) {
    const std::string arm = robot == left_.get() ? "mj_left" : "mj_right";
    franka::RobotState st = robot->populateFrankaState();
    const auto zj = robot->getModel()->zeroJacobian(franka::Frame::kEndEffector, st);
    const auto bj = robot->getModel()->bodyJacobian(franka::Frame::kEndEffector, st);
    const double h = 1e-6;
    for (int j = 0; j < 7; j++) {
      const int qa = qposOf(arm + "_joint" + std::to_string(j + 1));
      const double q0 = d_->qpos[qa];
      d_->qpos[qa] = q0 + h;
      mj_forward(m_, d_);
      const auto tp = robot->getModel()->pose(franka::Frame::kEndEffector, st);
      d_->qpos[qa] = q0 - h;
      mj_forward(m_, d_);
      const auto tm = robot->getModel()->pose(franka::Frame::kEndEffector, st);
      d_->qpos[qa] = q0;
      mj_forward(m_, d_);
      // linear part
      for (int r = 0; r < 3; r++) {
        const double fd = (T(tp, r, 3) - T(tm, r, 3)) / (2 * h);
        EXPECT_NEAR(J(zj, r, j), fd, 1e-5) << arm << " lin row " << r << " col " << j;
      }
      // angular part: skew(w) * 2h ~= R+ R-^T - I (in base frame)
      double S[3][3];
      for (int a = 0; a < 3; a++) {
        for (int b = 0; b < 3; b++) {
          double acc = 0;
          for (int k = 0; k < 3; k++) {
            acc += T(tp, a, k) * T(tm, b, k);
          }
          S[a][b] = acc;
        }
      }
      const double w[3] = {(S[2][1] - S[1][2]) / (4 * h), (S[0][2] - S[2][0]) / (4 * h),
                           (S[1][0] - S[0][1]) / (4 * h)};
      for (int r = 0; r < 3; r++) {
        EXPECT_NEAR(J(zj, 3 + r, j), w[r], 1e-5) << arm << " ang row " << r << " col " << j;
      }
    }
    // body Jacobian = blkdiag(R^T, R^T) * zero Jacobian, R = base->EE rotation
    const auto tee = robot->getModel()->pose(franka::Frame::kEndEffector, st);
    for (int c = 0; c < 7; c++) {
      for (int blk = 0; blk < 2; blk++) {
        for (int r = 0; r < 3; r++) {
          double acc = 0;
          for (int k = 0; k < 3; k++) {
            acc += T(tee, k, r) * J(zj, blk * 3 + k, c);
          }
          EXPECT_NEAR(J(bj, blk * 3 + r, c), acc, 1e-9);
        }
      }
    }
  }
}

TEST_F(SimParity, NoExternalForceGivesZeroExternalTorque) {
  const auto st = left_->populateFrankaState();
  for (int i = 0; i < 7; i++) {
    EXPECT_NEAR(st.tau_ext_hat_filtered[i], 0.0, 1e-6);
  }
}

TEST_F(SimParity, ExternalWrenchUsesLibfrankaSignAndExcludesFriction) {
  // The environment pushes the left hand UP with 10 N (and sideways 3 N). libfranka reports the
  // force the robot applies to the environment: (-3, 0, -10) N.
  const int hand = mj_name2id(m_, mjOBJ_BODY, "mj_left_hand");
  d_->xfrc_applied[6 * hand + 0] = 3.0;
  d_->xfrc_applied[6 * hand + 2] = 10.0;
  forward();
  // Dry joint friction does react to the push in MuJoCo (it is a constraint) ...
  double friction = 0;
  for (int i = 0; i < d_->nefc; i++) {
    if (d_->efc_type[i] == mjCNSTR_FRICTION_DOF) {
      friction += std::abs(d_->efc_force[i]);
    }
  }
  EXPECT_GT(friction, 0.05) << "test precondition: frictionloss should be active";
  // ... but it must not show up in the external torque: tau_ext = -J_com^T F exactly.
  const auto st = left_->populateFrankaState();
  std::array<double, 3> f{3.0, 0.0, 10.0};
  std::vector<mjtNum> jacp(3 * m_->nv);
  mj_jac(m_, d_, jacp.data(), nullptr, d_->xipos + 3 * hand, hand);
  for (int j = 0; j < 7; j++) {
    const int dof = dofOf("mj_left_joint" + std::to_string(j + 1));
    double tau_env = 0;
    for (int k = 0; k < 3; k++) {
      tau_env += jacp[k * m_->nv + dof] * f[k];
    }
    EXPECT_NEAR(st.tau_ext_hat_filtered[j], -tau_env, 1e-6) << "joint " << j + 1;
  }
  EXPECT_NEAR(st.O_F_ext_hat_K[0], -3.0, 1e-3);
  EXPECT_NEAR(st.O_F_ext_hat_K[1], 0.0, 1e-3);
  EXPECT_NEAR(st.O_F_ext_hat_K[2], -10.0, 1e-3);
  // the right arm is not touched
  const auto sr = right_->populateFrankaState();
  for (int i = 0; i < 7; i++) {
    EXPECT_NEAR(sr.tau_ext_hat_filtered[i], 0.0, 1e-6);
  }
}

TEST_F(SimParity, JointLimitIsNotAnExternalTorque) {
  d_->qpos[qposOf("mj_left_joint4")] = -0.03;  // beyond the Panda upper limit (-0.0698)
  forward();
  bool limit_active = false;
  for (int i = 0; i < d_->nefc; i++) {
    limit_active |= d_->efc_type[i] == mjCNSTR_LIMIT_JOINT;
  }
  ASSERT_TRUE(limit_active) << "test precondition: joint limit should be active";
  const auto st = left_->populateFrankaState();
  for (int i = 0; i < 7; i++) {
    EXPECT_NEAR(st.tau_ext_hat_filtered[i], 0.0, 1e-6) << "joint " << i + 1;
  }
}

TEST_F(SimParity, EndEffectorFramesAndMass) {
  const auto st = left_->populateFrankaState();
  const auto tee = left_->getModel()->pose(franka::Frame::kEndEffector, st);
  for (int i = 0; i < 16; i++) {
    EXPECT_NEAR(st.O_T_EE[i], tee[i], 1e-12) << "O_T_EE must be the TCP pose";
  }
  // flange -> TCP: 0.1034 m along flange z, rotated by -45 deg about z (Franka Hand)
  EXPECT_NEAR(T(st.F_T_EE, 2, 3), 0.1034, 1e-9);
  EXPECT_NEAR(T(st.F_T_EE, 0, 3), 0.0, 1e-9);
  EXPECT_NEAR(T(st.F_T_EE, 0, 0), std::cos(-M_PI / 4), 1e-6);
  EXPECT_NEAR(T(st.F_T_EE, 1, 0), std::sin(-M_PI / 4), 1e-6);
  EXPECT_NEAR(st.m_ee, 0.76, 1e-6);
  EXPECT_DOUBLE_EQ(st.m_load, 0.0);
}

TEST_F(SimParity, SetLoadGravityIsCompensated) {
  EXPECT_DOUBLE_EQ(left_->loadGravityTorque()[1], 0.0);
  const double mass = 1.5;
  left_->setLoad(mass, {0.0, 0.0, 0.15}, {0, 0, 0, 0, 0, 0, 0, 0, 0});
  const auto tau = left_->loadGravityTorque();
  // Torque that holds m*g at the load CoM: compare the virtual work for each joint, using an
  // independent finite difference of the CoM height.
  const franka::RobotState st = left_->populateFrankaState();
  EXPECT_DOUBLE_EQ(st.m_load, mass);
  auto com_height = [&]() {
    const int s = mj_name2id(m_, mjOBJ_SITE, "mj_left_flange_site");
    const double* p = d_->site_xpos + 3 * s;
    const double* r = d_->site_xmat + 9 * s;
    return p[2] + r[8] * 0.15;  // z of p + R*(0,0,0.15)
  };
  const double h = 1e-6;
  for (int j = 0; j < 7; j++) {
    const int qa = qposOf("mj_left_joint" + std::to_string(j + 1));
    const double q0 = d_->qpos[qa];
    d_->qpos[qa] = q0 + h;
    mj_kinematics(m_, d_);
    const double zp = com_height();
    d_->qpos[qa] = q0 - h;
    mj_kinematics(m_, d_);
    const double zm = com_height();
    d_->qpos[qa] = q0;
    mj_kinematics(m_, d_);
    // potential energy V = m g z -> holding torque = dV/dq
    EXPECT_NEAR(tau[j], mass * 9.81 * (zp - zm) / (2 * h), 1e-4) << "joint " << j + 1;
  }
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
