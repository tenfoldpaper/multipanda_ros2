# Changelog

## Changed 22.12.26
* Ported the packages to ROS2 Jazzy (Ubuntu 24.04).
* The simulation uses the upstream `mujoco_ros_pkgs` 2.2.0 instead of the fork, and MuJoCo 4.2.0 instead of 3.2.0. The docker image contains MuJoCo.
* `mujoco_ros2_control` is called `mujoco_ros_control` now. Own config files need the plugin `franka_hardware/FrankaMjControlPlugin`, see `docs/chapters/franka_bringup.md`.
* The visual meshes of the simulated Pandas are in geom group 1 now, because the new viewer hides group 2. Change this in own copies of the MuJoCo models as well, otherwise the robots are invisible.
* Simulation: fixed the Jacobians of arms whose base is not at the origin of the world, e.g. both arms of `dual_franka_sim.launch.py`. Cartesian controllers behave differently there now. This also affects Humble.
* Simulation: `FrankaState` follows the conventions of the real robot now. Own code and saved poses that rely on the old values have to be adapted:
    * `O_T_EE` is the tool center point of the hand instead of the flange, which is 0.1034 m further and turned by -45 degrees. `F_T_EE` is filled in as well.
    * `O_F_ext_hat_K`, `K_F_ext_hat_K` and `tau_ext_hat_filtered` have the opposite sign: what the robot applies to the environment is positive. They no longer include the friction of the joints.
* Simulation: added the force/torque sensor and the desired state in `FrankaState`, and fixed the error when the simulation is closed.
* The docker user is created at container start with the UID/GID of the host user. The image no longer contains user-specific data.
* Launch files pass the controller parameters with `--param-file`, which Jazzy requires.
* Fixed `cartesian_impedance_example_controller`, `joint_impedance_example_controller`, `cartesian_impedance_controller` and `joint_impedance_controller` computing torques from already freed memory. This also affects Humble.
* Fixed wrong file and controller names in `dual_franka.launch.py`, `dual_moveit.launch.py` and `single_controllers.yaml`.
* MoveIt loads the kinematics solvers, so pose goals work.
* `franka_robot_state_broadcaster` also publishes poses, wrenches, twists and joint states with standard ROS message types.
* The real robot driver offers the estimated external wrench as a `ros2_control` force/torque sensor, `<arm_id>_force_torque_sensor`.
* Added `franka_tests`, which tests the launch files, driver, controllers and simulations without a robot.

## Added 04.02.26
* Added tools/ directory for one-click installation and start-up scripts utilizing docker.
* Updated the installation instructions, especially one-click setup.

## Added 28.11.23
* Added dual panda arm moveit configurations and launch files. Still some bugs remaining, but plan & execute works.

## Added 23.11.23
* Implemented control loop re-running upon error recovery

## Added 16.11.23
* Implemented the error recovery fix from 15.11.23 to multi-arm

## Added 15.11.23
* Fixed the issue where error recovery was not working at all. This is a monkey patch; it does not use `ros2_control`'s error return type handling at all.

## Added 18.10.23
* Added working `dual_joint_velocity_example_controller`

## Added 17.10.23
* Added `write` interface
* Fixed multi-arm hardware interface to work with Franka state broadcaster
* Parametrized `franka_robot_state`'s `robot_name_`
* Added working `dual_joint_impedance_example_controller`

## Added 16.10.23
* Added basic multi-arm hardware interface. Currently, initialization and `read()` function work. 

## Added 12.10.23
* Added param setter services to allow run-time changing of stiffness, collision behavior, load, frames, etc.

## Added 11.10.23
* Added franka::ControlException handling in the control loop under `robot.cpp`
* Added error recovery server for triggering automatic recovery, under `franka_error_recovery_service_server`.
* Made corresponding changes to `franka_hardware_interface` and `robot`
* Added `ErrorRecovery.srv`
* Overhauled `prepare_command_mode_switch` to accommodate Cartesian interfaces with error checks
* Added Cartesian velocity interface and a corresponding example controller

## Added 10.10.23
* Added additional controller interfaces: joint position, joint velocity
* Added example controllers for the new interfaces
* Confirmed that switching between controllers at runtime with rqt_controller_manager woks.
## Added 06.10.23
* Added `franka_semantic_components` adapted for panda
* Updated `FrankaState.msg` to fit the ROS2 requirements
* Added `Errors.msg`
* Added working FrankaState broadcaster, which is included in `franka.launch.py`

## Added 05.10.23
* Added `model_base.hpp` and `model.hpp`; copy-pasted mostly from `franka_ros`
* Extended `robot.xpp` to have a pointer to the robot's model
* Added `FrankaState` to `franka_hardware_interface`; not yet exposed as a published topic.

## [Old from Franka]
### Added
* CI tests in Jenkins
* joint\_effort\_trajectory\_controller package that contains a version of the
 joint\_trajectory\_controller that can use the torque interface.
 [See this PR](https://github.com/ros-controls/ros2_controllers/pull/225)
* franka\_bringup package that contains various launch files to start controller examples or Moveit2
* franka\_moveit\_config package that contains a minimal moveit config to control the robot
* franka\_example\_controllers package that contains some example controllers to use
* franka\_hardware package that contains a plugin to access the robot
* franka\_msgs package that contains common message, service and action type definitions
* franka\_description package that contains all meshes and xacro files
* franka\_gripper package that offers action and service interfaces to use the Franka Hand gripper
