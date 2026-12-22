#include <vector>

#include <gtest/gtest.h>

#include <multi_mode_controller/utils/robot_limits.h>
#include <panda_motion_generators/base/poly_c2_joint_motion_generator_base.h>

using Vector7d = Eigen::Matrix<double, 7, 1>;
using robot_limits::RobotLimits;

// The planner of the joint motion generator without the ROS interface
class Planner : public panda_motion_generators::PolyC2JointMotionGeneratorBase<7> {
 public:
  explicit Planner(const RobotLimits& limits)
      : PolyC2JointMotionGeneratorBase<7>(limits.qD_max, limits.qDD_max), limits_(limits) {}

 private:
  bool checkTrajectoryPoint(const panda_motion_generators::JointGoal<7>& goal) override {
    return limits_.findTooFastJoint(goal.q, goal.qD) < 0;
  }
  RobotLimits limits_;
};

class JointMotion : public testing::TestWithParam<const char*> {
 protected:
  const RobotLimits limits = robot_limits::forRobot(GetParam());
  const Vector7d start =
      (Vector7d() << 0, -0.785, 0, -2.356, 0, 1.571, 0.785).finished();
};

TEST_P(JointMotion, ReachesTheTargetWithoutJumps) {
  for (int count = 1; count <= 4; ++count) {
    Planner planner(limits);
    planner.setCurrentPose(start);
    std::vector<Vector7d> via_poses;
    for (int i = 1; i <= count; ++i) {
      via_poses.push_back(start + Vector7d::Constant(i % 2 == 1 ? 0.2 * i : 0.1 * i));
    }
    const Vector7d target = via_poses.back();
    ASSERT_TRUE(planner.generateTrajectory(std::move(via_poses), 0.3));

    panda_motion_generators::JointGoal<7> goal;
    Vector7d last = start;
    double progress = 0;
    double remaining = 0;
    while (progress < 1) {
      ASSERT_TRUE(planner.step(false, goal, progress, remaining));
      // At most one step of 1 ms with the maximum velocity
      EXPECT_LT((goal.q - last).cwiseAbs().maxCoeff(), 0.001 * limits.qD_max.maxCoeff());
      last = goal.q;
    }
    EXPECT_LT((last - target).cwiseAbs().maxCoeff(), 1e-4) << count << " via poses";
    EXPECT_LT(goal.qD.cwiseAbs().maxCoeff(), 1e-2) << count << " via poses";
  }
}

TEST_P(JointMotion, IsSlowEnoughCloseToTheJointLimits) {
  Vector7d close = start;
  close[0] = limits.q_max[0] - 0.15;
  Vector7d closer = start;
  closer[0] = limits.q_max[0] - 0.05;
  Vector7d far = start;
  far[0] = -1;
  for (const double v_scale : {0.1, 1.0}) {
    Planner planner(limits);
    planner.setCurrentPose(far);
    const bool accepted = planner.generateTrajectory({close, closer}, v_scale);
    // Only the FR3 has to be slower there
    EXPECT_EQ(accepted, v_scale < 1 || limits.robot_type == "panda");
  }
}

INSTANTIATE_TEST_SUITE_P(Robots, JointMotion, testing::Values("panda", "fr3"));

TEST(RobotLimits, DependOnPositionAndDirection) {
  const auto panda = robot_limits::forRobot("panda");
  EXPECT_EQ(panda.maxSpeed(0, 2.89, true), 2.175);
  const auto fr3 = robot_limits::forRobot("fr3");
  EXPECT_EQ(fr3.maxSpeed(0, 0, true), 2.62);
  EXPECT_NEAR(fr3.maxSpeed(0, 2.7, true), 0.8999, 1e-3);
  EXPECT_EQ(fr3.maxSpeed(0, 2.7, false), 2.62);
  EXPECT_EQ(fr3.maxSpeed(0, 2.9, true), 0);
  EXPECT_EQ(fr3.maxSpeed(0, 3.0, true), 0);
  EXPECT_NEAR(fr3.maxSpeed(5, 0.6, false), 0.8389, 1e-3);
  EXPECT_THROW(robot_limits::forRobot("fr4"), std::invalid_argument);
}

TEST(RobotLimits, RejectInvalidVelocities) {
  const auto fr3 = robot_limits::forRobot("fr3");
  Vector7d q = (Vector7d() << 0, -0.785, 0, -2.356, 0, 1.571, 0.785).finished();
  Vector7d qD = Vector7d::Zero();
  EXPECT_EQ(fr3.findTooFastJoint(q, qD), -1);
  qD[3] = std::nan("");
  EXPECT_EQ(fr3.findTooFastJoint(q, qD), 3);
}
