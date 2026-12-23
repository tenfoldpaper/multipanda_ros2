# Changelog

## Changed 23.12.26
* ROS nodes in the container are only reachable from the same computer by default. Setups with several computers need `./run --network`, with their own `--domain-id`.
* The driver of the real robot does not start without a real-time kernel, unless the environment variable `FRANKA_ALLOW_NON_REALTIME=1` is set. For the Panda, the kernel was not detected reliably before, because of a bug in `libfranka` 0.9.2.
* The docker image builds with `Release` if no build type is given.
* `./run` works without a display, e.g. via ssh, and uses the current display when it opens a shell in an existing container.
* The installation guide clones the branch `jazzy`.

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
* Added a docker image for the FR3 with `libfranka` 0.20.5: `./tools/setup_env fr3` and `./run fr3`. The Panda stays the default.
* Added the description and simulation of the FR3: `franka_sim.launch.py`, `dual_franka_sim.launch.py` and `visualize_franka.launch.py` have the argument `robot_type` (`panda` or `fr3`), which defaults to the robot of the docker image. The arm is called `fr3` in the single-arm simulation.
* Added the FR3 to the launch files of the real robot and MoveIt, with the same argument `robot_type`. The multi-mode controller and the motion generators use the limits of the robot in use, including the lower velocities that the FR3 allows close to its joint limits.
* Fixed `panda_poly_c2_joint_motion_generator` with more than one via pose: the motion stopped before the last pose, and with three or more via poses the desired position jumped. This also affects Humble.
* The motion generators print an error and stop if arguments are missing.
* `dual_moveit.launch.py`: the grippers are called `<arm_id>_gripper` and move the fingers of their arm. Before, both were called `panda_gripper`. Fixed their names in `dual_panda_controllers.yaml` as well.
* Fixed the names of the fingers in `sim_dual_panda_joint_limits.yaml`.
* `franka_gripper_node.yaml` applies to grippers with any name.
* `panda_arm.xacro` uses the new `franka_arm.xacro`, which is shared by both robots. The resulting description of the Panda did not change.
* The driver says which container to use if the connected robot does not match `libfranka`.
* The driver limits the rate of joint and Cartesian velocity commands itself. In `libfranka` this is off by default since 0.10.
* The driver requests the realtime priority of its control loops itself. `libfranka` no longer does this since 0.18.
* Fixed the driver mixing up arms if the name of one is part of the name of the other, e.g. `fr3` and `fr3_left`: starting or stopping one arm also switched the other one. The same applies to `dual_joint_impedance_example_controller` and `dual_joint_velocity_example_controller`.
* Fixed the driver rejecting to switch several arms at once if they use different command types, or if both stop a Cartesian controller. This also affects Humble.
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
