#  Copyright (c) 2021 Franka Emika GmbH
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.

# This file is an adapted version of
# https://github.com/ros-planning/moveit_resources/blob/ca3f7930c630581b5504f3b22c40b4f82ee6369d/panda_moveit_config/launch/demo.launch.py

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, Shutdown)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, EnvironmentVariable, FindExecutable,
                                  LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)

    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except EnvironmentError:  # parent of IOError, OSError *and* WindowsError where available
        return None

robot_ip_1_parameter_name = 'robot_ip_1'
robot_ip_2_parameter_name = 'robot_ip_2'
load_gripper_1_parameter_name = 'load_gripper_1'
load_gripper_2_parameter_name = 'load_gripper_2'
arm_id_1_parameter_name = 'arm_id_1'
arm_id_2_parameter_name = 'arm_id_2'
use_fake_hardware_parameter_name = 'use_fake_hardware'
fake_sensor_commands_parameter_name = 'fake_sensor_commands'

# The files of a robot contain its name, e.g. config/dual_fr3_joint_limits.yaml. To add a robot, add
# its files and an entry here.
ROBOTS = ['panda', 'fr3']


def launch_setup(context):
    robot_type = LaunchConfiguration('robot_type').perform(context)
    parent_frame = "base_link"

    robot_ip_1 = LaunchConfiguration(robot_ip_1_parameter_name)
    robot_ip_2 = LaunchConfiguration(robot_ip_2_parameter_name)

    arm_id_1 = LaunchConfiguration(arm_id_1_parameter_name)
    arm_id_2 = LaunchConfiguration(arm_id_2_parameter_name)

    load_gripper_1 = LaunchConfiguration(load_gripper_1_parameter_name)
    load_gripper_2 = LaunchConfiguration(load_gripper_2_parameter_name)

    use_fake_hardware = LaunchConfiguration(use_fake_hardware_parameter_name)
    fake_sensor_commands = LaunchConfiguration(fake_sensor_commands_parameter_name)

    # planning_context
    franka_xacro_file = os.path.join(get_package_share_directory('franka_description'), 'robots', 'real',
                                     f'dual_{robot_type}_arm.urdf.xacro')
    # robot_description_config = Command(
    #     [FindExecutable(name='xacro'), ' ', franka_xacro_file, ' hand:=', load_gripper,
    #      ' robot_ip:=', robot_ip, ' use_fake_hardware:=', use_fake_hardware,
    #      ' fake_sensor_commands:=', fake_sensor_commands])

    robot_description_config = Command(
        [FindExecutable(name='xacro'), ' ', franka_xacro_file, 
         ' hand_1:=', load_gripper_1, ' hand_2:=', load_gripper_2,
         ' robot_ip_1:=', robot_ip_1, ' robot_ip_2:=', robot_ip_2, 
         ' arm_id_1:=', arm_id_1, ' arm_id_2:=', arm_id_2,
         ' use_fake_hardware:=', use_fake_hardware,
         ' fake_sensor_commands:=', fake_sensor_commands])

    robot_description = {
        'robot_description': ParameterValue(robot_description_config, value_type=str)
    }

    franka_semantic_xacro_file = os.path.join(get_package_share_directory('franka_moveit_config'),
                                              'srdf',
                                              f'dual_{robot_type}.srdf.xacro')
    robot_description_semantic_config = Command(
        [FindExecutable(name='xacro'), ' ', franka_semantic_xacro_file, ' hand_1:=', load_gripper_1, ' hand_2:=', load_gripper_2, ' arm_id_1:=', arm_id_1, ' arm_id_2:=', arm_id_2, ' parent_frame:=', parent_frame]
    )
    robot_description_semantic = {
        'robot_description_semantic': ParameterValue(
            robot_description_semantic_config, value_type=str)
    }

    kinematics_yaml = {
        'robot_description_kinematics': load_yaml(
            'franka_moveit_config', 'config/kinematics.yaml'
        )
    }

    # Acceleration limits, required by the time parameterization
    joint_limits = {
        'robot_description_planning': load_yaml(
            'franka_moveit_config', f'config/dual_{robot_type}_joint_limits.yaml'
        )
    }

    # Planning Functionality
    ompl_planning_pipeline_config = {
        'move_group': {
            'planning_plugins': ['ompl_interface/OMPLPlanner'],
            'request_adapters': [
                'default_planning_request_adapters/ResolveConstraintFrames',
                'default_planning_request_adapters/ValidateWorkspaceBounds',
                'default_planning_request_adapters/CheckStartStateBounds',
                'default_planning_request_adapters/CheckStartStateCollision',
            ],
            'response_adapters': [
                'default_planning_response_adapters/AddTimeOptimalParameterization',
                'default_planning_response_adapters/ValidateSolution',
                'default_planning_response_adapters/DisplayMotionPath',
            ],
            'start_state_max_bounds_error': 0.1,
        }
    }
    ompl_planning_yaml = load_yaml(
        'franka_moveit_config', 'config/ompl_planning.yaml'
    )
    ompl_planning_pipeline_config['move_group'].update(ompl_planning_yaml)

    # Trajectory Execution Functionality
    moveit_simple_controllers_yaml = load_yaml(
        'franka_moveit_config', f'config/dual_{robot_type}_controllers.yaml'
    )
    moveit_controllers = {
        'moveit_simple_controller_manager': moveit_simple_controllers_yaml,
        'moveit_controller_manager': 'moveit_simple_controller_manager'
                                     '/MoveItSimpleControllerManager',
    }

    trajectory_execution = {
        'moveit_manage_controllers': True,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.01,
    }

    planning_scene_monitor_parameters = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
    }

    # Start the actual move_group node/action server
    run_move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            joint_limits,
            ompl_planning_pipeline_config,
            trajectory_execution,
            moveit_controllers,
            planning_scene_monitor_parameters,
        ],
    )

    # RViz
    rviz_base = os.path.join(get_package_share_directory('franka_moveit_config'), 'rviz')
    rviz_full_config = os.path.join(rviz_base, 'dual_moveit.rviz')

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        arguments=['-d', rviz_full_config],
        parameters=[
            robot_description,
            robot_description_semantic,
            ompl_planning_pipeline_config,
            kinematics_yaml,
            joint_limits,
        ],
    )

    # Publish TF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[robot_description],
    )

    ros2_controllers_path = os.path.join(
        get_package_share_directory('franka_moveit_config'),
        'config',
        f'dual_{robot_type}_ros_controllers.yaml',
    )
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[ros2_controllers_path],
        output={
            'stdout': 'screen',
            'stderr': 'screen',
        },
        on_exit=Shutdown(),
    )

    # Load controllers
    load_controllers = []
    for controller, extra_args in [
        (f'dual_{robot_type}_arm_controller', ''),
        ('joint_state_broadcaster',
         '--controller-ros-args "-r joint_states:=franka/joint_states"'),
    ]:
        load_controllers += [
            ExecuteProcess(
                cmd=['ros2 run controller_manager spawner {} --param-file {} {}'.format(
                    controller, ros2_controllers_path, extra_args)],
                shell=True,
                output='screen',
            )
        ]

    # Warehouse mongodb server
    db_config = LaunchConfiguration('db')
    mongodb_server_node = Node(
        package='warehouse_ros_mongo',
        executable='mongo_wrapper_ros.py',
        parameters=[
            {'warehouse_port': 33829},
            {'warehouse_host': 'localhost'},
            {'warehouse_plugin': 'warehouse_ros_mongo::MongoDatabaseConnection'},
        ],
        output='screen',
        condition=IfCondition(db_config)
    )

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[
            {'source_list': ['franka/joint_states',
                             [arm_id_1, '_gripper/joint_states'],
                             [arm_id_2, '_gripper/joint_states']],
             'rate': 30}],
    )

    gripper_1_launch_file = GroupAction([  # keeps the arguments of the two grippers apart
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([PathJoinSubstitution(
                [FindPackageShare('franka_gripper'), 'launch', 'gripper.launch.py'])]),
            launch_arguments={'robot_ip': robot_ip_1,
                              'arm_id': arm_id_1,
                              use_fake_hardware_parameter_name: use_fake_hardware}.items(),
            condition=IfCondition(load_gripper_1)
        )
    ])
    gripper_2_launch_file = GroupAction([  # keeps the arguments of the two grippers apart
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([PathJoinSubstitution(
                [FindPackageShare('franka_gripper'), 'launch', 'gripper.launch.py'])]),
            launch_arguments={'robot_ip': robot_ip_2,
                              'arm_id': arm_id_2,
                              use_fake_hardware_parameter_name: use_fake_hardware}.items(),
            condition=IfCondition(load_gripper_2)
        )
    ])

    return [
        rviz_node,
        robot_state_publisher,
        run_move_group_node,
        ros2_control_node,
        mongodb_server_node,
        joint_state_publisher,
        gripper_1_launch_file,
        gripper_2_launch_file,
        *load_controllers,
    ]


def generate_launch_description():
    robot_type_arg = DeclareLaunchArgument(
        'robot_type',
        default_value=EnvironmentVariable('FRANKA_ROBOT_TYPE', default_value='panda'),
        choices=list(ROBOTS),
        description='Which robot to control. Defaults to the robot of the docker image.')
    db_arg = DeclareLaunchArgument(
        'db', default_value='False', description='Database flag'
    )
    robot_ip_1_arg = DeclareLaunchArgument(
        robot_ip_1_parameter_name,
        description='Hostname or IP address of robot 1.')
    robot_ip_2_arg = DeclareLaunchArgument(
        robot_ip_2_parameter_name,
        description='Hostname or IP address of robot 2.')
    arm_id_1_arg = DeclareLaunchArgument(
        arm_id_1_parameter_name,
        description='Unique arm ID of robot 1.')
    arm_id_2_arg = DeclareLaunchArgument(
        arm_id_2_parameter_name,
        description='Unique arm ID of robot 2.')
    load_gripper_1_arg = DeclareLaunchArgument(
            load_gripper_1_parameter_name,
            default_value='false',
            description='Use Franka Gripper as an end-effector, otherwise, the robot is loaded '
                        'without an end-effector.')
    load_gripper_2_arg = DeclareLaunchArgument(
            load_gripper_2_parameter_name,
            default_value='false',
            description='Use Franka Gripper as an end-effector, otherwise, the robot is loaded '
                        'without an end-effector.')
    use_fake_hardware_arg = DeclareLaunchArgument(
        use_fake_hardware_parameter_name,
        default_value='false',
        description='Use fake hardware')
    fake_sensor_commands_arg = DeclareLaunchArgument(
        fake_sensor_commands_parameter_name,
        default_value='false',
        description="Fake sensor commands. Only valid when '{}' is true".format(
            use_fake_hardware_parameter_name))

    return LaunchDescription([
        robot_type_arg,
        db_arg,
        robot_ip_1_arg,
        robot_ip_2_arg,
        arm_id_1_arg,
        arm_id_2_arg,
        load_gripper_1_arg,
        load_gripper_2_arg,
        use_fake_hardware_arg,
        fake_sensor_commands_arg,
        # Tells the nodes which limits apply, see multi_mode_controller/utils/robot_limits.h
        SetEnvironmentVariable('FRANKA_ROBOT_TYPE', LaunchConfiguration('robot_type')),
        OpaqueFunction(function=launch_setup),
    ])
