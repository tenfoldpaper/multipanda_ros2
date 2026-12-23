#pragma once

#include <iostream>
#include <map>
#include <string>
#include <array>
#include <mutex>
#include <vector>
#include <franka/robot_state.h>
#include "franka_hardware/sim/model_sim.hpp"
#include "franka_hardware/common/control_mode.h"

namespace franka_hardware{
  class FrankaMjHardwareSystem; // for friending

class RobotSim{
public:
    RobotSim() = delete;
    RobotSim(std::string& robot_name, bool has_gripper) : robot_name_(robot_name), has_gripper_(has_gripper) {}
    ~RobotSim() = default;
    franka_hardware::ModelSim* getModel();
    /// Creates the model wrapper around the given MuJoCo model/data (call before populateIndices).
    void attachModel(const mjModel* m, mjData* d){
      franka_hardware_model_ = std::make_unique<ModelSim>(m, d);
    }
    bool populateIndices();
    franka::RobotState populateFrankaState();
    /// Stores the constraint torques of the last simulation step, without the friction and the limits
    /// of the joints.
    /// Has to be called after a step: the forces of the single constraints are not valid during it.
    void updateConstraintTorques();

    /// Load configured with the (simulated) set_load service. Like libfranka, its gravity is
    /// compensated (see loadGravityTorque) and it is reported in the robot state.
    void setLoad(double mass, const std::array<double, 3>& F_x_Cload,
                 const std::array<double, 9>& I_load);
    /// Joint torques that hold the configured load against gravity. Zero without a load.
    std::array<double, 7> loadGravityTorque();

private:
    std::string robot_name_;
    std::array<int, 9UL> link_indices_; // for nbody indexing
    std::array<int, 9UL> joint_site_indices_; // the joint sites positioned at the root acc. to the DH param 
    std::array<int, 7UL> joint_indices_; // for njnt indexing
    std::array<int, 7UL> joint_qpos_indices_; // for qpos (nq x 1) indexing
    std::array<int, 7UL> joint_qvel_indices_; // for qvel (nv x 1) indexing
    std::array<int, 7UL> act_trq_indices_; // part of nu
    std::array<int, 7UL> act_pos_indices_; // part of nu
    std::array<int, 7UL> act_vel_indices_; // part of nu

    std::array<int, 2UL> gripper_joint_indices_;
    std::array<int, 2UL> gripper_joint_qpos_indices_;
    std::array<int, 2UL> gripper_joint_qvel_indices_;
    
    int gripper_act_idx_;
    std::vector<int> ee_body_indices_; // <robot>_hand and its children: the end effector (m_ee)

    bool setModelIndices();

    /* Franka State parameters */
    franka::RobotState current_state_; // <- pack all of them into franka::RobotState
    // and many more... to be included at a later time

    /* Franka Model parameters */
    std::array<double, 16> pose_;
    std::array<double, 49> mass_;
    std::array<double, 7> qfrc_bias_; // coriolis + gravity
    std::array<double, 42> zeroJacobian_;
    std::array<double, 42> bodyJacobian_;
    std::array<double, 7> constraint_torques_{}; // contacts etc., without joint friction and limits
    std::vector<mjtNum> xfrc_joint_torque_; // J^T * xfrc_applied (nv x 1), e.g. GUI perturbations
    std::unique_ptr<ModelSim> franka_hardware_model_; // 

    /* Load of set_load, written by the thread of the service */
    struct Load {
      double mass = 0;
      std::array<double, 3> F_x_C{};
      std::array<double, 9> I{};
    };
    std::mutex load_mutex_;
    Load load_;
    Load getLoad();
    std::vector<mjtNum> load_jacobian_; // 3 x nv

    void setMasses(const mjModel* m, const mjData* d); // m_ee, m_load, m_total, ...

    const int kNumberOfJoints = 7;
    ControlMode control_mode_;
    bool has_gripper_;

    friend class FrankaMjHardwareSystem;
    
};
} // namespace franka_hardware