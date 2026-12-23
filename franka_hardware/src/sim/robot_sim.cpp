#include "franka_hardware/sim/robot_sim.hpp"
#include <cmath>
#include <cstring>
#include <Eigen/Dense>

namespace franka_hardware{ 

namespace {

/// Converts a position and a quaternion (w, x, y, z) to a column-major 4x4 matrix, like libfranka's.
std::array<double, 16> toColumnMajorTransform(const double (&position)[3], const double (&quaternion)[4]){
  double rotation[9] = {0};
  mju_quat2Mat(rotation, quaternion);
  std::array<double, 16> transform{};
  for(int col = 0; col < 3; col++){
    for(int row = 0; row < 3; row++){
      transform[4 * col + row] = rotation[3 * row + col];
    }
  }
  for(int row = 0; row < 3; row++){
    transform[12 + row] = position[row];
  }
  transform[15] = 1;
  return transform;
}

} // namespace

bool RobotSim::populateIndices(){
  const mjModel* m_ = franka_hardware_model_->getMjModel();
  // body index loop
  for(int n = 0; n < kNumberOfJoints+2; n++){
    std::string link_name = robot_name_ + "_link" + std::to_string(n);
    int body_id = mj_name2id(m_, mjOBJ_BODY, link_name.c_str());
    if(body_id != -1){
      link_indices_[n] = body_id;
    }
    else{
      std::cerr << "No mjOBJ_BODY called " << link_name << " found" << std::endl;
      return false;
    }
  }

  // joint site loop
  for(int n = 0; n < kNumberOfJoints+2; n++){
    std::string site_name;
    if(n < kNumberOfJoints){
      site_name = robot_name_ + "_joint" + std::to_string(n+1) + "_site";
    }
    else if (n == kNumberOfJoints){
      site_name = robot_name_ + "_flange_site";
    }
    else{
      site_name = robot_name_ + "_ee_site";
    }

    int site_id = mj_name2id(m_, mjOBJ_SITE, site_name.c_str());
    if(site_id != -1){
      joint_site_indices_[n] = site_id;
    }
    else{
      std::cerr << "No mjOBJ_SITE called " << site_name << " found" << std::endl;
      return false;
    }
  }

  // joint index loop
  for(int n = 0; n < kNumberOfJoints; n++){
    std::string joint_name = robot_name_ + "_joint" + std::to_string(n+1);
    int joint_id = mj_name2id(m_, mjOBJ_JOINT, joint_name.c_str());
    if(joint_id != -1){
      joint_indices_[n] = joint_id;
      joint_qvel_indices_[n] = m_->jnt_dofadr[joint_id]; // for qvel (nv x 1) indexing
      joint_qpos_indices_[n] = m_->jnt_qposadr[joint_id]; // for qpos (nq x 1) indexing
    }
    else{
      std::cerr << "No mjOBJ_JOINT called " << joint_name << " found" << std::endl;
      return false;
    }
  }

  // Find the actuator indices for each of the robot's torque and velocity actuators
  for(int n = 0; n < kNumberOfJoints; n++){
    std::string joint_name = robot_name_ + "_joint" + std::to_string(n+1);
    std::string trq_name = robot_name_ + "_act_trq" + std::to_string(n+1);
    std::string vel_name = robot_name_ + "_act_vel" + std::to_string(n+1);
    std::string pos_name = robot_name_ + "_act_pos" + std::to_string(n+1);
    int trq_id = mj_name2id(m_, mjOBJ_ACTUATOR, trq_name.c_str());
    int vel_id = mj_name2id(m_, mjOBJ_ACTUATOR, vel_name.c_str());
    int pos_id = mj_name2id(m_, mjOBJ_ACTUATOR, pos_name.c_str());
    if(trq_id != -1){
      act_trq_indices_[n] = trq_id;
    }
    else{
      std::cerr << "No torque mjOBJ_ACTUATOR " << trq_name << " found for " << joint_name<< std::endl; 
      return false;
    }
    if(vel_id != -1){
      act_vel_indices_[n] = vel_id;
    }
    else{
      std::cerr << "No velocity mjOBJ_ACTUATOR " << vel_name << " found for " << joint_name << std::endl; 
      return false;
    }
    if(pos_id != -1){
      act_pos_indices_[n] = pos_id;
    }
    else{
      std::cerr << "No position mjOBJ_ACTUATOR " << pos_name << " found for " << joint_name << std::endl; 
      return false;
    }
  }

  // Gripper
  if(has_gripper_){
    // gripper joint loop
    for(int n = 0; n < 2; n++){
      std::string joint_name = robot_name_ + "_finger_joint" + std::to_string(n+1); //left, then right
      int joint_id = mj_name2id(m_, mjOBJ_JOINT, joint_name.c_str());
      if(joint_id != -1){
        gripper_joint_indices_[n] = joint_id;
        gripper_joint_qvel_indices_[n] = m_->jnt_dofadr[joint_id]; // for qvel (nv x 1) indexing
        gripper_joint_qpos_indices_[n] = m_->jnt_qposadr[joint_id]; // for qpos (nq x 1) indexing
      }
      else{
        std::cerr << "No joint found for " << joint_name << std::endl; 
        return false;
      }
    }
    // gripper act loop
    std::string act_name = robot_name_ + "_act_gripper";
    int act_id = mj_name2id(m_, mjOBJ_ACTUATOR, act_name.c_str());
    if(act_id != -1){
      gripper_act_idx_ = act_id;
    }
    else{
      std::cerr << "No mjOBJ_ACTUATOR " << act_name << " found for gripper" << std::endl; 
      return false;
    }
  }
  // The hand with its fingers is what the real robot knows as the end effector (Desk settings).
  // Models without a hand do not have it.
  ee_body_indices_.clear();
  const int hand = mj_name2id(m_, mjOBJ_BODY, (robot_name_ + "_hand").c_str());
  for(int body = hand; hand != -1 && body < m_->nbody; body++){
    int ancestor = body;
    while(ancestor > hand){
      ancestor = m_->body_parentid[ancestor];
    }
    if(ancestor == hand){
      ee_body_indices_.push_back(body);
    }
  }
  load_jacobian_.assign(3 * m_->nv, 0.0);
  setModelIndices();
  return true;
}

void RobotSim::updateConstraintTorques(){
  const mjModel* m = franka_hardware_model_->getMjModel();
  const mjData* d = franka_hardware_model_->getMjData();
  const bool is_sparse = mj_isSparse(m);
  for(int i=0; i<kNumberOfJoints; i++){
    const int dof = joint_qvel_indices_[i];
    constraint_torques_[i] = d->qfrc_constraint[dof];
    // The friction constraints come directly after the ne equality constraints, then the limits
    for(int row = d->ne; row < d->ne + d->nf + d->nl; row++){
      if(d->efc_type[row] == mjCNSTR_FRICTION_DOF && d->efc_id[row] == dof){
        constraint_torques_[i] -= d->efc_force[row];
      }
      else if(d->efc_type[row] == mjCNSTR_LIMIT_JOINT && d->efc_id[row] == joint_indices_[i]){
        // The Jacobian of a joint limit has a single entry: 1 at the lower, -1 at the upper limit
        const mjtNum sign = is_sparse ? d->efc_J[d->efc_J_rowadr[row]] : d->efc_J[row * m->nv + dof];
        constraint_torques_[i] -= sign * d->efc_force[row];
      }
    }
  }
}

void RobotSim::setLoad(double mass, const std::array<double, 3>& F_x_Cload,
                       const std::array<double, 9>& I_load){
  std::lock_guard<std::mutex> guard(load_mutex_);
  load_.mass = mass;
  load_.F_x_C = F_x_Cload;
  load_.I = I_load;
}

RobotSim::Load RobotSim::getLoad(){
  std::lock_guard<std::mutex> guard(load_mutex_);
  return load_;
}

std::array<double, 7> RobotSim::loadGravityTorque(){
  std::array<double, 7> torques{};
  const Load load = getLoad();
  if(load.mass <= 0){
    return torques;
  }
  const mjModel* m = franka_hardware_model_->getMjModel();
  const mjData* d = franka_hardware_model_->getMjData();
  // Center of mass of the load in the world frame
  const int flange = joint_site_indices_[7];
  mjtNum com[3];
  mju_mulMatVec3(com, d->site_xmat + 9 * flange, load.F_x_C.data());
  mju_addTo3(com, d->site_xpos + 3 * flange);
  // tau = J_com^T * (-m * g)
  mj_jac(m, d, load_jacobian_.data(), nullptr, com, m->site_bodyid[flange]);
  for(int i=0; i<kNumberOfJoints; i++){
    for(int k=0; k<3; k++){
      torques[i] -= load_jacobian_[k * m->nv + joint_qvel_indices_[i]] * load.mass * m->opt.gravity[k];
    }
  }
  return torques;
}

void RobotSim::setMasses(const mjModel* m, const mjData* d){
  double m_ee = 0;
  mjtNum com[3] = {0};
  for(const int body : ee_body_indices_){
    m_ee += m->body_mass[body];
    mju_addToScl3(com, d->xipos + 3 * body, m->body_mass[body]);
  }
  current_state_.m_ee = m_ee;
  current_state_.F_x_Cee.fill(0);
  if(m_ee > 0){
    const int flange = joint_site_indices_[7];
    mju_scl3(com, com, 1 / m_ee);
    mju_subFrom3(com, d->site_xpos + 3 * flange);
    mju_mulMatTVec3(current_state_.F_x_Cee.data(), d->site_xmat + 9 * flange, com);
  }
  const Load load = getLoad();
  current_state_.m_load = load.mass;
  current_state_.F_x_Cload = load.F_x_C;
  current_state_.I_load = load.I;
  current_state_.m_total = m_ee + load.mass;
  current_state_.F_x_Ctotal.fill(0);
  for(size_t k=0; k<3 && current_state_.m_total > 0; k++){
    current_state_.F_x_Ctotal[k] = (m_ee * current_state_.F_x_Cee[k] + load.mass * load.F_x_C[k])
                                   / current_state_.m_total;
  }
}

franka::RobotState RobotSim::populateFrankaState(){
  /*
    Incomplete:
    std::array<double, 7UL> q_d_; // desired ...
    std::array<double, 7UL> dq_d_; // desired ...
    std::array<double, 7UL> ddq_d_; // desired ...
    std::array<double, 7UL> tau_J_d_; // desired ...
    std::array<double, 7UL> dtau_J_; // derivative joint torque
    
    franka::RobotState current_state_; // <- pack all of them into franka::RobotState
  */
  const mjModel* m = franka_hardware_model_->getMjModel();
  mjData* d = franka_hardware_model_->getMjData();
  double tau_ext_hat_filtered[7] = {0};

  // Cartesian forces in xfrc_applied (e.g. the perturbation dragged in the MuJoCo GUI with
  // Ctrl + right mouse button, or forces set by plugins) act on the body CoM and are never mapped
  // into qfrc_applied; MuJoCo adds J^T * xfrc internally. Map them here so that they appear in
  // the external joint torque like a real contact force would.
  xfrc_joint_torque_.assign(m->nv, 0.0);
  for(int b = 1; b < m->nbody; b++){
    const mjtNum* xfrc = d->xfrc_applied + 6 * b;
    if(xfrc[0] == 0.0 && xfrc[1] == 0.0 && xfrc[2] == 0.0 &&
       xfrc[3] == 0.0 && xfrc[4] == 0.0 && xfrc[5] == 0.0){
      continue;
    }
    mj_applyFT(m, d, xfrc, xfrc + 3, d->xipos + 3 * b, b, xfrc_joint_torque_.data());
  }
  for(int i=0; i<kNumberOfJoints; i++){
    current_state_.q[i] = d->qpos[joint_qpos_indices_[i]];
    current_state_.dq[i] = d->qvel[joint_qvel_indices_[i]];
    current_state_.theta[i] = current_state_.q[i];  // the simulated joints are rigid
    current_state_.dtheta[i] = current_state_.dq[i];
    // the actual franka publishes non-zero values when in gravcomp mode, so add the qfrc_gravcomp to match that
    current_state_.tau_J[i] = d->actuator_force[act_trq_indices_[i]] + d->qfrc_gravcomp[joint_qvel_indices_[i]]; 
    // External joint torque = forces injected in joint space (qfrc_applied)
    // + Cartesian forces injected on bodies (xfrc_applied, e.g. GUI perturbation)
    // + contacts (gripping, bumping into the environment), which MuJoCo solves
    // as constraints, see updateConstraintTorques().
    // Note: this also includes equality constraints of the arm's joints, if
    // the model has any, but neither the friction nor the limits of the joints.
    // Negative, because libfranka counts what the robot applies to the
    // environment as positive. The wrenches below get their sign from here.
    tau_ext_hat_filtered[i] = -(
      d->qfrc_applied[joint_qvel_indices_[i]] +
      xfrc_joint_torque_[joint_qvel_indices_[i]] +
      constraint_torques_[i]);
    current_state_.tau_ext_hat_filtered[i] = tau_ext_hat_filtered[i];
  }

  // Recover the external end-effector wrench F from the external joint
  // torques tau via damped least squares, i.e. the textbook DLS solution
  // to the (overdetermined, for a 7-DoF arm) system J^T * F = tau:
  //
  //   F = (J * J^T + lambda^2 * I)^-1 * J * tau
  //   JJt_damped * F = J * tau
  //
  // lambda regularizes the solve near kinematic singularities, where
  // J * J^T alone becomes ill-conditioned.
  //
  // This assumes tau is caused entirely by a single wrench applied at the
  // TCP/EE site (matching how the real Franka defines O_F_ext_hat_K); a
  // contact elsewhere on the arm will still yield a nonzero but physically
  // misleading result here.
  using Matrix6x7 = Eigen::Matrix<double, 6, 7, Eigen::RowMajor>;
  using Matrix3RowMajor = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
  using Matrix6d = Eigen::Matrix<double, 6, 6>;
  using Vector6d = Eigen::Matrix<double, 6, 1>;
  using Vector7d = Eigen::Matrix<double, 7, 1>;

  double jacobian_data[42] = {0};
  franka_hardware_model_->get6x7Jacobian(
    jacobian_data, joint_site_indices_[8]);
  const Eigen::Map<const Matrix6x7> J(jacobian_data);
  const Eigen::Map<const Vector7d> tau(tau_ext_hat_filtered);

  constexpr double lambda = 1.0e-4;
  const Matrix6d JJt_damped =
    J * J.transpose() + (lambda * lambda) * Matrix6d::Identity();
  const Vector6d wrench_world = JJt_damped.ldlt().solve(J * tau);

  // mj_jacSite returns a world-frame Jacobian. O_F_ext_hat_K is the wrench
  // at the end-effector, expressed in the robot base frame, so only rotate
  // its force and moment components; do not shift the wrench origin.
  double base_position[3] = {0};
  double base_quaternion[4] = {0};
  double rotation_data[9] = {0};
  franka_hardware_model_->getXPosQuatbyLink(
    base_position, base_quaternion, link_indices_[0]);
  mju_quat2Mat(rotation_data, base_quaternion);
  const Eigen::Map<const Matrix3RowMajor> rotation_world_from_base(
    rotation_data);

  Vector6d wrench_base;
  wrench_base.head<3>() =
    rotation_world_from_base.transpose() * wrench_world.head<3>();
  wrench_base.tail<3>() =
    rotation_world_from_base.transpose() * wrench_world.tail<3>();

  for(int i=0; i<6; i++){
    current_state_.O_F_ext_hat_K[i] = wrench_base(i);
  }

  // K_F_ext_hat_K is the same wrench, expressed in the stiffness frame. The simulated robot has no
  // separate stiffness frame, so this is the end-effector frame, like on an unconfigured real robot.
  const Eigen::Map<const Matrix3RowMajor> rotation_world_from_ee(
    d->site_xmat + 9 * joint_site_indices_[8]);
  Eigen::Map<Vector6d> K_F_ext(current_state_.K_F_ext_hat_K.data());
  K_F_ext.head<3>() = rotation_world_from_ee.transpose() * wrench_world.head<3>();
  K_F_ext.tail<3>() = rotation_world_from_ee.transpose() * wrench_world.tail<3>();

  // Pose of the end effector in the base frame, and in the flange frame. The simulated robot has no
  // separate nominal end effector or stiffness frame, so these are the same as the end effector.
  double position[3] = {0};
  double quaternion[4] = {0};
  franka_hardware_model_->getBSiteInALinkframe(position, quaternion, link_indices_[0], joint_site_indices_[8]);
  current_state_.O_T_EE = toColumnMajorTransform(position, quaternion);
  franka_hardware_model_->getBSiteInASiteframe(position, quaternion, joint_site_indices_[7], joint_site_indices_[8]);
  current_state_.F_T_EE = toColumnMajorTransform(position, quaternion);
  current_state_.F_T_NE = current_state_.F_T_EE;
  const std::array<double, 16> identity{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  current_state_.NE_T_EE = identity;
  current_state_.EE_T_K = identity;

  setMasses(m, d);

  current_state_.time = franka::Duration(static_cast<uint64_t>(std::llround(d->time * 1000.0)));

  return current_state_;
}

franka_hardware::ModelSim* RobotSim::getModel() {
      return franka_hardware_model_.get();
}

bool RobotSim::setModelIndices(){
  franka_hardware_model_->setIndices(link_indices_,
                                     joint_site_indices_,
                                     joint_indices_,
                                     joint_qpos_indices_,
                                     joint_qvel_indices_,
                                     act_trq_indices_,
                                     act_pos_indices_,
                                     act_vel_indices_);
  return true;
}

} // namespace franka_hardware
