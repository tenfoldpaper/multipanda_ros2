# Documentation for multipanda_ros2
`multipanda_ros2` is a `ros2_control`-based framework for the popular, now unsupported, Franka Emika Robot (Panda) and its successor, the Franka Research 3 (FR3).
It is built on ROS2 Jazzy, and as a consequence, Ubuntu 24.04. Support for newer versions will be released as they come.
It is capable of controlling an arbitrary number of locally connected FCI-enabled robots accessible via their IP addresses.
The primary features of the framework include:
- ROS2 compatibility (naturally)
- 1khz access to robot data, i.e. the state and model
- All control modes offered by `libfranka`, i.e. torque, joint position/velocity, Cartesian position/velocity (only for real robots), regardless of how many robots are being controlled
- Franka Hand gripper integration
- MuJoCo simulation with identical interfaces to the real robot

In each of the following sections, in-depth details about the various parts of the framework are introduced. The aim of the documentation is to make the package more understandable and easily customizable for your own uses.

## Installation guide
Please see the [main README.md](../README.md) for installation instructions.

## In-depth documentation

### [franka_bringup][bringup]
The `franka_bringup` package contains all the launch files that are used to start the framework.

### [franka_description][description]
The  `franka_description` package is where the robot URDF, `ros2_control` configuration, and MuJoCo `xml` files are stored.

### [franka_hardware][hardware]
The `franka_hardware` package is the core of `multipanda_ros2`. This is where the bulk of the code for interfacing with both the real and simulated robots is. Information on how to use the default Franka Hand grippers is also described here.

### [multimode_controller][mmc]
The `multimode_controller` is a standard `ros2_control` controller, but uses its own controller implementation format, called _controllets_. It is designed to reduce the amount of programming overhead, and to allow extremely fast switching between different controllers within the same control mode.

### [garmi_packages][garmi]
The packages inside the `garmi_packages` folder constitute an example of how you can create a mobile manipulator platform using this package. It shows you how the packages can be structured, so as to maintain a good code structure.

## Other packages

### franka_control2
A `ros2_control` node copied from the original repo. All the real robot launch files execute this particular version, instead of the one installed using `apt install`, for better transparency. It is identical to the default `ros2_control`'s node.

### franka_example_controllers
A series of example controllers for both one-arm and two-arm cases, some written by Franka Emika, some by me. It is intended to be used as a starting point for writing a new controller.
Please see the example controllers (I recommend `subcriber/cartesian_impedance_controller.cpp/hpp`) on how to structure your own one.

It is split into two categories: a `comless` group, which is the collection of example controllers from Franka that execute a hard-coded trajectory, and has no subscribers. The `subscriber` group, as the name implies, includes a subscriber which you can publish goal messages to.

Generally, you should keep in mind the following checklist:
- Make sure to export your controller as a plugin at the end of the `.cpp` file, like:
``` cpp
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_example_controllers::CartesianImpedanceExampleController,
                       controller_interface::ControllerInterface)
```
- Add the controller to `CMakeLists.txt` under `add_library` section,
- Update the `franka_example_controllers.xml` file with the new controller so that your controller can be found,
- Add your new controller (make sure the names all match) to the `.yaml` config file in `franka_bringup`.

### franka_gripper
Franka Hand action server written by Franka Emika, copied from their repository.

### franka_moveit_config
A package that contains the `moveit` configuration files, along with example launch files. `moveit.launch.py` and `dual_moveit.launch.py` are for the real robot, `sim_moveit.launch.py` and `sim_dual_moveit.launch.py` for the simulation. The argument `robot_type` selects the robot, `panda` or `fr3`; it defaults to the robot of the docker image.

| | Panda | FR3 |
| --- | --- | --- |
| Planning groups, single arm | `panda_arm`, `panda_manipulator` | `fr3_arm`, `fr3_manipulator` |
| Planning group of two arms | `dual_panda` | `dual_fr3` |
| Trajectory controllers | `panda_arm_controller`, `dual_panda_arm_controller` | `fr3_arm_controller`, `dual_fr3_arm_controller` |
| Files in `config`, e.g. | `panda_joint_limits.yaml` | `fr3_joint_limits.yaml` |

The FR3 has to be slower the closer a joint is to its limit, which MoveIt does not know. `fr3_joint_limits.yaml` therefore contains lower velocities than the robot allows. Closer than 0.6 rad to a joint limit, plan with a low velocity scaling. The named pose `extended` bends the elbow of the FR3 a bit more, because its joint 4 cannot be stretched as far.

### franka_msgs
All custom messages/services/actions are included here, except for the ones used by the multi-mode controller.

### franka_robot_state_broadcaster
This implements two broadcasters that publishes the robot model and state data at a lower frequency as a ROS2 topic. It interfaces with `franka_semantic_components`.

Besides the complete `FrankaState` on `~/robot_state`, the state broadcaster publishes these topics with standard message types, so that they work with tools like RViz and PlotJuggler:

| Topic | Type | `franka::RobotState` |
| --- | --- | --- |
| `~/current_pose` | `geometry_msgs/PoseStamped` | `O_T_EE` |
| `~/last_desired_pose` | `geometry_msgs/PoseStamped` | `O_T_EE_d` |
| `~/desired_end_effector_twist` | `geometry_msgs/TwistStamped` | `O_dP_EE_d` |
| `~/external_wrench_in_stiffness_frame` | `geometry_msgs/WrenchStamped` | `K_F_ext_hat_K` |
| `~/external_wrench_in_base_frame` | `geometry_msgs/WrenchStamped` | `O_F_ext_hat_K` |
| `~/measured_joint_states` | `sensor_msgs/JointState` | `q`, `dq`, `tau_J` |
| `~/desired_joint_states` | `sensor_msgs/JointState` | `q_d`, `dq_d`, `tau_J_d` |
| `~/external_joint_torques` | `sensor_msgs/JointState` (effort only) | `tau_ext_hat_filtered` |

Parameters of the state broadcaster:
- `arm_id`: name of the arm.
- `frequency`: publishing frequency of all topics in Hz, 30 by default.
- `publish_standard_topics`: set it to `false` to only publish `~/robot_state`.
- `stiffness_frame_id`: `frame_id` of `~/external_wrench_in_stiffness_frame`. By default, it is `<arm_id>_hand_tcp` if the robot description has a hand and `<arm_id>_link8` otherwise. Set it if you change the end effector frame (in Desk or with `set_tcp_frame`) or the stiffness frame (`set_stiffness_frame`), because the broadcaster only passes this name on.

The wrenches have the sign of `libfranka`: forces that the robot applies to the environment are positive.

### franka_tests
Tests that do not need a robot. `test_launch_files.py` starts all launch files of the real robot on mock hardware. The other tests run the real driver, the broadcasters and all controllers from the configuration files in `franka_bringup`. For these, the driver is compiled with a fake `Robot` class (`fake_robot/`), which simulates the joints instead of connecting to a robot. It does not reproduce the dynamics or the safety checks of a real robot, so passing tests do not replace careful first runs on the real one.

`test_simulation.py` and `test_simulation_scenarios.py` start the MuJoCo simulations without a window. They run their controllers and grippers, check the Jacobians and the external wrench, and move the robots with MoveIt.

When you add a controller to one of the config files of `franka_bringup`, it is tested automatically.

### franka_semantic_components
A `SemanticComponentInterface` wrapper for processing the robot model and state data that is updated at 1khz from the main `franka_hardware` package. This provides the interfaces for those data that you can use in your `ros2_control` controllers.



[bringup]: ./chapters/franka_bringup.md
[description]: ./chapters/franka_description.md
[hardware]: ./chapters/franka_hardware.md
[mmc]: ./chapters/franka_multi_mode_controller.md
[garmi]: ./chapters/garmi.md

[libfranka-instructions]: https://frankaemika.github.io/docs/installation_linux.html
[mujoco-instructions]: https://mujoco.readthedocs.io/en/latest/programming/#building-mujoco-from-source
[humble-instructions]: https://docs.ros.org/en/humble/Installation.html