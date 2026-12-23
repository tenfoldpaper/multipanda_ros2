# multipanda_ros2
## A sim- and real Panda robot integration based on the `ros2_control` framework
<img src="docs/images/single_sim.png" alt="" height="250">
<img src="docs/images/dual_sim.png" alt=""   height="250">
<img src="docs/images/garmi_sim.png" alt=""  height="250">

This project implements most features from the original `franka_ros` repository in ROS2 Jazzy, specifically for the Franka Emika Robot (Panda).
This project significantly expands upon the original `franka_ros2` from the company, who dropped the support for the Pandas.

Additionally, multi-arm mujoco simulation has been integrated, meaning you can now run the same controller on both simulated and real robots. 
The simulation is designed as a plugin to the [`mujoco_ros_pkg`](https://github.com/ubi-agni/mujoco_ros_pkgs/). 

It uses the unmodified upstream repository, which is included as a submodule and pinned to version 2.2.0 (commit `3529d12`), with MuJoCo 4.2.0. Its generic `SystemInterface` is used for simple robot setups (e.g. a Panda arm mounted on a mobile base).

Both the Panda and its successor, the Franka Research 3 (FR3), are supported.

## Documentation

Documentation for this project is available [here](./docs/main.md).

## Working features
More thorough information is available in the documentation.

* Real robot:
    * FrankaState broadcaster, which also publishes poses, wrenches and joint states with standard message types
    * External wrench as a standard `ros2_control` force/torque sensor
    * All control interfaces (torque, position, velocity, Cartesian).
    * Example controllers for all interfaces
    * Controllers are swappable using rqt_controller_manager
    * Runtime franka::ControlException error recovery via `~/service_server/error_recovery`
        * Upon recovery, the previously executed control loop will be executed again, so no reloading necessary.
    * Runtime internal parameter setter services much like what is offered in the updated `franka_ros2`
* Sim robot:
    * Same as the real robot, except Cartesian command interface is not available, and there is no plan to implement this for now.
    * Gripper server with identical interface to the real gripper (i.e. action servers)
    * Example controllers for the real single-arm listed above, that correspond to those interfaces, work out of the box.
    * FrankaState implements the basics: torque, measured and desired joint position/velocity, `O_T_EE` and the external wrench, which is also available as a force/torque sensor.
    * Model provides all the existing functions: `pose`, `zeroJacobian`, `bodyJacobian`, `mass`, `gravity`, `coriolis`.
        * Gravity for now just returns the corresponding `qfrc_gravcomp` force from mujoco.
        * Coriolis = `qfrc_bias - qfrc_gravcomp`
    * Camera is available as part of `mujoco_ros_pkg`'s features. You can simply add a `<camera>` object in your mujoco XML file, and the package will handle them.
    * With `mujoco_ros_control/MujocoRosSystem` of `mujoco_ros_pkgs`, you can easily add components with additional degrees of freedom to your robot. Take a look at `garmi_packages/garmi_description/robots/*.ros2_control.xacro` for an example on how to do this.

## Known issues
* The default `franka_moveit_config` package depends on `warehouse_ros_mongo`, which has been deprecated. It has been changed to `warehouse_ros_sqlite` for now to ensure that `rosdep install` works properly. For now, please refer to this discussion [here](https://discourse.ros.org/t/fixing-moveit2-humble-moveit-ros-benchmarks-package/32048) for a potential solution; once a proper solution has been identified, it will be added.

## Installation with One-Click Installer (Recommended)
1. Clone the repository recursively to include **mujoco_ros_pkgs**:
```
git clone --recursive -b jazzy https://github.com/tenfoldpaper/multipanda_ros2.git
```
2. Then cd into the cloned repository:
```
cd multipanda_ros2
```
3. Build the docker image for your robot by running one command (takes some time):
```
./tools/setup_env panda   # Franka Emika Robot (Panda)
./tools/setup_env fr3     # Franka Research 3
```
No `libfranka` version supports both robots, so each robot has its own image. If you use both, build both; they share everything except `libfranka`.

| Robot | Robot system version | `libfranka` | Container | `ROS_DOMAIN_ID` |
| --- | --- | --- | --- | --- |
| `panda` (default) | 4.2.1 or newer 4.x | 0.9.2 | `multipanda-jazzy-$(id -un)` | 1 |
| `fr3` | 5.9.0 or newer | 0.20.5 | `multipanda-jazzy-fr3-$(id -un)` | 2 |

The launch files for the real robot, the simulation and MoveIt use the robot of the docker image. The names of a single FR3 start with `fr3` instead of `panda`, e.g. `fr3_joint1`, `fr3_gripper` and `fr3_arm_controller`.

The FR3 has only been tested in the simulation and with a fake robot so far. When you use the real FR3 for the first time, start slowly and keep the emergency stop within reach.

4. Once the image is built, start the development container with the same robot, e.g. `./run fr3`. Without an argument, both scripts use the Panda:
```
./run
```
The two containers can run at the same time, each with its own build of the workspace. They use different ROS domains, so that a command for one robot does not reach the other one.

ROS nodes on other computers cannot connect by default, so several people can work in the same network. If your setup needs more than one computer, allow it and choose a domain that nobody else in the network uses:
```
./run panda --network --domain-id 42
```
These options apply when the container is created. `./run` prints the settings in use.

Default config allows for communication in the network, gpu access, display forwarding for GUI applications, hardware devices, etc. By default the script opens a bash shell inside the container as a developer user (password can be modified in `tools/entrypoint.sh`) in ros2 workspace under ~/multipanda_ws. The developer user gets the UID and GID of your host user when the container starts, so files created in the mounted repository belong to you.

5. Build ROS2 packages with:
```
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```
* The docker image also uses `Release` if you do not give a build type. Do not control a real robot with a `Debug` build, since it may be too slow for the 1 kHz control loop.
* To build only the packages for the real robot, without the simulation, run this instead:
    ```
    colcon build --packages-ignore-regex 'mujoco_ros.*' --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_SIM=OFF
    ```
* In case there are some problems with missing packages, try running the following commands inside the container before `colcon build`:
    ```
    sudo apt update && \
    rosdep update && \
    rosdep install --from-paths src --ignore-src -y -r
    ```
6. To verify that the installation was successful, run:
```
source ~/multipanda_ws/install/setup.bash && \
ros2 launch franka_bringup franka.launch.py robot_ip:=none use_fake_hardware:=true use_rviz:=true
```
* This should open up RViz with one arm on mock hardware, no robot needed
* To start the MuJoCo simulation, run `ros2 launch franka_bringup franka_sim.launch.py unpause:=true`. Without `unpause:=true`, it starts paused; press space in the MuJoCo window to run it.
    * Without a display, e.g. via ssh, add `headless:=true no_render:=true`.
    * It simulates the robot of the docker image. To choose the robot yourself, add `robot_type:=panda` or `robot_type:=fr3`; both work in both images.
* To open the docker container in additional terminal, use *docker exec* command:
    ```
    docker exec -it --user developer multipanda-jazzy-$(id -un) bash
    ```
    or run `./run` again with the same robot.
7. (OPTIONAL) Check that the connection to the robot, RT kernel and screen are all working fine (make sure that FCI feature is activated). 
    - You can check if docker is properly linked to your screen by running:
        - `ros2 run rviz2 rviz2`
    - For RT kernel and robot connection, run
        - `/opt/libfranka/bin/communication_test <robot-ip>`
    - The driver of the real robot does not start without a real-time kernel. If you accept that control cycles can be missed and the robot may stop abruptly, allow it for a single launch:
        - `FRANKA_ALLOW_NON_REALTIME=1 ros2 launch franka_bringup franka.launch.py robot_ip:=<robot-ip>`

### Updating an existing installation
The simulator submodule has moved to another repository and the docker image contains MuJoCo now, so both have to be updated:
```
git submodule sync && git submodule update --init
./tools/setup_env
docker rm -f multipanda-jazzy-$(id -un)
./run
```
For the FR3, use `./tools/setup_env fr3`, `multipanda-jazzy-fr3-$(id -un)` and `./run fr3` instead.

`./run` restarts an existing container with its old image, and tells you if a newer one exists. To use the new image, the container has to be removed once. Stop the robot first. This also deletes everything stored only inside the container, such as the `build`, `install` and `log` folders, so build the workspace again afterwards. The repository itself is mounted from the host and stays.

## Tests
`franka_tests` starts all launch files of the real robot on mock hardware. It also runs the real driver and all controllers, connected to a fake robot, and the MuJoCo simulations with their controllers. After building, run:
```
colcon test --packages-select franka_tests --event-handlers console_direct+ --ctest-args -j2
colcon test-result --verbose
```
The tests use their own `ROS_DOMAIN_ID` and never connect to a robot. They do need CPU time, so do not run them on a computer that is controlling a robot at the same time.

## Manual Installation Guide (Not recommended)
(These steps are for the `humble` branch. Tested on Ubuntu 22.04, ROS2 Humble, Panda 4.2.2 & 4.2.1, `libfranka` 0.9.2 and MuJoCo 3.2.0)
On a computer running Ubuntu 22.04 and real-time kernel (if you wish to use it with a real robot), do the following:
1. Install ROS2 Humble by following their [instructions][humble-instructions] and create a workspace.
5. Install library dependencies:
    - Install [Eigen **3.3.9**](https://gitlab.com/libeigen/eigen/-/releases/3.3.9). Remove Eigen 3.4.0 if that was installed from following the `libfranka` steps.
        - Some functions will break if you use Eigen 3.4.0, and will fail to compile.
    - Install [`dq-robotics`](https://dqrobotics.github.io/) C++ version
2. Build `libfranka` 0.9.2 from source: 
    - Install dependencies: `sudo apt-get install -y build-essential cmake git libpoco-dev  libfmt-dev`
        - (Ideally, you should already have `build-essential`, `cmake` and `git`already installed)
    - Clone the `libfranka` repo: `git clone https://github.com/frankaemika/libfranka.git`
    && mkdir /home/user/Libraries/libfranka \
    && cd libfranka \
    - Check out 0.9.2 and update the submodules:
        ``` bash
        cd libfranka
        git checkout 0.9.2 
        git submodule init 
        git submodule update 
        ```
    - Build the library, and install it to the directory of your choice (here, `~/Libraries/libfranka`)
        ``` bash
        mkdir build && cd build
        cmake -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF -DCMAKE_INSTALL_PREFIX=/home/user/Libraries/libfranka ..
        cmake --build .
        cmake --install .
        ```

3. Build MuJoCo **3.2.0** (required by `mujoco_ros_pkg`) from source by following the [instructions][mujoco-instructions].
4. Install `mujoco_ros_pkg`, specifically [this fork](https://github.com/tenfoldpaper/mujoco_ros_pkgs), which the `humble` branch uses.
6. Clone this repository (i.e. the multipanda) into your workspace's `src` folder.
7. Install the dependencies by running this rosdep command from the workspace root: 
    
    `rosdep install --from-paths src -y --ignore-src`
7. Export the `{mujoco/libfranka}/lib/cmake` directories as a `CMAKE_PREFIX_PATH` in your environment, i.e.
    - in `~/.bashrc`, `export CMAKE_PREFIX_PATH={path to mujoco installation}/lib/cmake:{path to libfranka installation}/lib/cmake`
8. Add the build path to your `LD_LIBRARY_PATH` by adding the following line to your `~/.bashrc`: 
    
    `export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:{path to libfranka install}/lib:{path to mujoco's install}/lib`
9. Source the workspace, then in your workspace root, call: 
    
    `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release`
    - The paths to mujoco and libfranka are added to `CMAKE_PREFIX_PATH`, so no separate args are needed.
    - The MuJoCo path is the INSTALLED folder's directory. The `lib` folder should only have the two `.so` files, and a folder called `cmake`.
    - Likewise, the `libfranka` path should contain the `cmake` folder and the `.so` files.
10. To run:
    - Single arm:
        1. with real robot, source the workspace, and run:
            - Default: `ros2 launch franka_bringup franka.launch.py robot_ip:=<fci-ip>`.
            - Multi-mode: `ros2 launch franka_bringup multimode_franka.launch.py robot_ip_1:=<fci-ip>`.
            - `arm_id` is fixed to `panda`.
        2. for simulated robot, source the workspace, and run:
            - Default: `ros2 launch franka_bringup franka_sim.launch.py`.
            - `arm_id` is fixed to `panda`.
            - Currently, only the robot with gripper attachment is available.
    - Dual arm:
        1. with real robot, source the workspace, and run:
            - Default: `ros2 launch franka_bringup dual_franka.launch.py robot_ip_1:=<robot-1-fci-ip> robot_ip_2:=<robot-2-fci-ip> arm_id_1=<robot-1-name> arm_id_2=<robot-2-name>`.
            - Multi-mode: `ros2 launch franka_bringup dual_multimode_franka.launch.py robot_ip_1:=<robot-1-fci-ip> robot_ip_2:=<robot-2-fci-ip> arm_id_1=<robot-1-name> arm_id_2=<robot-2-name>`.
            - There is no default `arm_id`.
            - Grippers are set to true by default; add `hand_n=false` to disable this.
        2. for simulated robot, source the workspace, and run:
            - Default: `ros2 launch franka_bringup dual_franka_sim.launch.py`.
            - `arm_id_1=mj_left` and `arm_id_2=mj_right` by default.
    - Garmi (mobile manipulator with two Panda arms):
        1. for simulated robot, source the workspace, and run:
            - `ros2 launch garmi_bringup sim_garmi.launch.py`

## Citation 
If multipanda_ros2 framework helps your research, please cite our paper:

**[Bridging the Sim-to-Real Gap with multipanda_ros2: A Real-Time ROS2 Framework for Multimanual Systems](https://ieeexplore.ieee.org/document/11696149)** 

```bibtex
@INPROCEEDINGS{škerlj2026multipanda_ros2,
      title={Bridging the Sim-to-Real Gap with multipanda_ros2: A Real-Time ROS2 Framework for Multimanual Systems}, 
      author={Škerlj, Jon and Bien, Seongjin and Naceri, Abdeldjallil and Haddadin, Sami},
      booktitle={2026 IEEE International Conference on Robotics and Automation (ICRA)},
      year={2026},
      pages={9679-9686},
      doi={10.1109/ICRA57385.2026.11696149},
      url={https://ieeexplore.ieee.org/document/11696149}
}
```

## Credits
The original version is forked from mcbed's port of franka_ros2 for [humble][mcbed-humble].

## License

All packages of `multipanda_ros2` are licensed under the [Apache 2.0 license][apache-2.0], following `franka_ros2`.

[apache-2.0]: https://www.apache.org/licenses/LICENSE-2.0.html
[fci-docs]: https://frankaemika.github.io/docs
[mcbed-humble]: https://github.com/mcbed/franka_ros2/tree/humble
[libfranka-instructions]: https://frankaemika.github.io/docs/installation_linux.html
[mujoco-instructions]: https://mujoco.readthedocs.io/en/latest/programming/#building-mujoco-from-source
[humble-instructions]: https://docs.ros.org/en/humble/Installation.html
