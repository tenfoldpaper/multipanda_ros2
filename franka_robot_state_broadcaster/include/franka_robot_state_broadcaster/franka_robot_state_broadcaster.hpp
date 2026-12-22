#pragma once

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "franka_msgs/msg/franka_state.hpp"
#include "franka_msgs/msg/errors.hpp"
#include "franka_semantic_components/franka_robot_state.hpp"

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "realtime_tools/realtime_publisher.hpp"



namespace franka_robot_state_broadcaster{

/// A topic with a standard message type that is published without blocking the control loop
template <typename MessageT>
struct StandardTopic {
    std::unique_ptr<realtime_tools::RealtimePublisher<MessageT>> publisher;
    MessageT message;

    void create(rclcpp_lifecycle::LifecycleNode& node, const std::string& name) {
        publisher = std::make_unique<realtime_tools::RealtimePublisher<MessageT>>(
            node.create_publisher<MessageT>(name, rclcpp::SystemDefaultsQoS()));
    }

    void publish(const rclcpp::Time& time) {
        message.header.stamp = time;
        publisher->try_publish(message);
    }
};

class FrankaRobotStateBroadcaster : public controller_interface::ControllerInterface {
    public:

    // Lifecycle state transition functions
    controller_interface::CallbackReturn on_init() override;

    controller_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State& previous_state) override;

    // Update loop
    controller_interface::return_type update(const rclcpp::Time& time,
                                            const rclcpp::Duration& period) override;

    // Configuration
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;
    
    protected:
    
    std::string arm_id;
    std::string state_interface_name{"robot_state"};
    std::shared_ptr<rclcpp::Publisher<franka_msgs::msg::FrankaState>> franka_state_publisher;
    std::shared_ptr<realtime_tools::RealtimePublisher<franka_msgs::msg::FrankaState>>
        realtime_franka_state_publisher;   
    std::unique_ptr<franka_semantic_components::FrankaRobotState> franka_robot_state;
    size_t arm_count;
    rclcpp::Time last_pub_;
    double frequency;

    private:
    void create_standard_topics();
    void publish_standard_topics(const rclcpp::Time& time);

    bool standard_topics_enabled{true};
    StandardTopic<geometry_msgs::msg::PoseStamped> current_pose;
    StandardTopic<geometry_msgs::msg::PoseStamped> last_desired_pose;
    StandardTopic<geometry_msgs::msg::TwistStamped> desired_end_effector_twist;
    StandardTopic<geometry_msgs::msg::WrenchStamped> external_wrench_in_stiffness_frame;
    StandardTopic<geometry_msgs::msg::WrenchStamped> external_wrench_in_base_frame;
    StandardTopic<sensor_msgs::msg::JointState> measured_joint_states;
    StandardTopic<sensor_msgs::msg::JointState> desired_joint_states;
    StandardTopic<sensor_msgs::msg::JointState> external_joint_torques;
};

} // namespace franka_robot_state_broadcaster