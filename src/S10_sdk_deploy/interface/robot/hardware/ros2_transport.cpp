#include "hardware/ros2_transport.hpp"

#if __has_include("rclcpp/generic_subscription.hpp") && __has_include("rclcpp/generic_publisher.hpp")
#define S10_TRANSPORT_GENERIC_PUBSUB 1
// Generic publisher/subscription are non-template methods compiled in librclcpp.so;
// skipping node_impl.hpp avoids parsing ~25k lines of unused typed pub/sub/service templates.
#ifndef RCLCPP__NODE_IMPL_HPP_
#define RCLCPP__NODE_IMPL_HPP_
#endif
#else
#define S10_TRANSPORT_GENERIC_PUBSUB 0
#endif

#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/utilities.hpp"

#if S10_TRANSPORT_GENERIC_PUBSUB
#include "rclcpp/create_generic_publisher.hpp"
#include "rclcpp/create_generic_subscription.hpp"
#include "rclcpp/generic_publisher.hpp"
#include "rclcpp/generic_subscription.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "drdds/msg/detail/battery_data__struct.hpp"
#include "drdds/msg/detail/battery_data__type_support.hpp"
#include "drdds/msg/detail/imu_data__struct.hpp"
#include "drdds/msg/detail/imu_data__type_support.hpp"
#include "drdds/msg/detail/joints_data__struct.hpp"
#include "drdds/msg/detail/joints_data__type_support.hpp"
#include "drdds/msg/detail/joints_data_cmd__struct.hpp"
#include "drdds/msg/detail/joints_data_cmd__type_support.hpp"
#else
#include "drdds/msg/battery_data.hpp"
#include "drdds/msg/imu_data.hpp"
#include "drdds/msg/joints_data.hpp"
#include "drdds/msg/joints_data_cmd.hpp"
#endif

#include <vector>

namespace s10_ros2 {

void Init(int argc, char** argv) {
    rclcpp::init(argc, argv);
}

void Shutdown() {
    rclcpp::shutdown();
}

bool Ok() {
    return rclcpp::ok();
}

struct HardwareTransport::Impl {
    rclcpp::Node::SharedPtr node;
#if S10_TRANSPORT_GENERIC_PUBSUB
    rclcpp::GenericPublisher::SharedPtr joint_cmd_pub;
    rclcpp::GenericSubscription::SharedPtr joint_data_sub;
    rclcpp::GenericSubscription::SharedPtr imu_data_sub;
    rclcpp::GenericSubscription::SharedPtr health_data_sub;
    rclcpp::Serialization<drdds::msg::JointsDataCmd> ser_joint_cmd;
    rclcpp::Serialization<drdds::msg::JointsData> ser_joint_data;
    rclcpp::Serialization<drdds::msg::ImuData> ser_imu_data;
    rclcpp::Serialization<drdds::msg::BatteryData> ser_battery_data;
#else
    rclcpp::Publisher<drdds::msg::JointsDataCmd>::SharedPtr joint_cmd_pub;
    rclcpp::Subscription<drdds::msg::JointsData>::SharedPtr joint_data_sub;
    rclcpp::Subscription<drdds::msg::ImuData>::SharedPtr imu_data_sub;
    rclcpp::Subscription<drdds::msg::BatteryData>::SharedPtr health_data_sub;
#endif
};

HardwareTransport::HardwareTransport(const std::string& node_name)
    : impl_(std::make_unique<Impl>()) {
    impl_->node = std::make_shared<rclcpp::Node>(node_name);
}

HardwareTransport::~HardwareTransport() = default;

std::shared_ptr<rclcpp::Node> HardwareTransport::GetNode() const {
    return impl_->node;
}

void HardwareTransport::StartHardwareTopics(int dof_num,
                                            JointsCallback on_joints,
                                            ImuCallback on_imu,
                                            BatteryCallback on_battery) {
    auto handle_joints = [dof_num, cb = std::move(on_joints)](const drdds::msg::JointsData& msg) {
        std::vector<RawJointSample> samples(dof_num);
        for (int i = 0; i < dof_num; ++i) {
            const auto& j = msg.data.joints_data[i];
            samples[i].position = j.position;
            samples[i].velocity = j.velocity;
            samples[i].torque = j.torque;
            samples[i].motion_temp = static_cast<float>(j.motion_temp);
            samples[i].driver_temp = static_cast<float>(j.driver_temp);
            samples[i].status_word = j.status_word;
        }
        cb(samples.data(), dof_num, rclcpp::Time(msg.header.stamp).seconds());
    };

    auto handle_imu = [cb = std::move(on_imu)](const drdds::msg::ImuData& msg) {
        cb(msg.data.roll, msg.data.pitch, msg.data.yaw,
           msg.data.acc_x, msg.data.acc_y, msg.data.acc_z,
           msg.data.omega_x, msg.data.omega_y, msg.data.omega_z,
           rclcpp::Time(msg.header.stamp).seconds());
    };

    auto handle_battery = [cb = std::move(on_battery)](const drdds::msg::BatteryData& msg) {
        cb(static_cast<float>(msg.data[0].battery_level));
    };

#if S10_TRANSPORT_GENERIC_PUBSUB
    auto topics_if = impl_->node->get_node_topics_interface();
    impl_->joint_cmd_pub = rclcpp::create_generic_publisher(
        topics_if, "/JOINTS_CMD", "drdds/msg/JointsDataCmd", rclcpp::QoS(10));
    impl_->joint_data_sub = rclcpp::create_generic_subscription(
        topics_if, "/JOINTS_DATA", "drdds/msg/JointsData", rclcpp::QoS(10).best_effort(),
        [this, handle_joints](std::shared_ptr<rclcpp::SerializedMessage> raw) {
            drdds::msg::JointsData msg;
            impl_->ser_joint_data.deserialize_message(raw.get(), &msg);
            handle_joints(msg);
        });
    impl_->imu_data_sub = rclcpp::create_generic_subscription(
        topics_if, "/IMU_DATA", "drdds/msg/ImuData", rclcpp::SensorDataQoS(),
        [this, handle_imu](std::shared_ptr<rclcpp::SerializedMessage> raw) {
            drdds::msg::ImuData msg;
            impl_->ser_imu_data.deserialize_message(raw.get(), &msg);
            handle_imu(msg);
        });
    impl_->health_data_sub = rclcpp::create_generic_subscription(
        topics_if, "/BATTERY_DATA", "drdds/msg/BatteryData", rclcpp::QoS(10),
        [this, handle_battery](std::shared_ptr<rclcpp::SerializedMessage> raw) {
            drdds::msg::BatteryData msg;
            impl_->ser_battery_data.deserialize_message(raw.get(), &msg);
            handle_battery(msg);
        });
#else
    impl_->joint_cmd_pub = impl_->node->create_publisher<drdds::msg::JointsDataCmd>("/JOINTS_CMD", 10);
    impl_->joint_data_sub = impl_->node->create_subscription<drdds::msg::JointsData>(
        "/JOINTS_DATA", rclcpp::QoS(10).best_effort(),
        [handle_joints](const drdds::msg::JointsData::SharedPtr msg) { handle_joints(*msg); });
    impl_->imu_data_sub = impl_->node->create_subscription<drdds::msg::ImuData>(
        "/IMU_DATA", rclcpp::SensorDataQoS(),
        [handle_imu](const drdds::msg::ImuData::SharedPtr msg) { handle_imu(*msg); });
    impl_->health_data_sub = impl_->node->create_subscription<drdds::msg::BatteryData>(
        "/BATTERY_DATA", 10,
        [handle_battery](const drdds::msg::BatteryData::SharedPtr msg) { handle_battery(*msg); });
#endif
}

void HardwareTransport::PublishJointsCmd(const RawJointCmd* cmds, int dof_num) {
    drdds::msg::JointsDataCmd msg;
    for (int i = 0; i < dof_num; ++i) {
        auto& dst = msg.data.joints_data[i];
        dst.position = cmds[i].position;
        dst.velocity = cmds[i].velocity;
        dst.torque = cmds[i].torque;
        dst.kp = cmds[i].kp;
        dst.kd = cmds[i].kd;
        dst.control_word = cmds[i].control_word;
    }
#if S10_TRANSPORT_GENERIC_PUBSUB
    rclcpp::SerializedMessage serialized;
    impl_->ser_joint_cmd.serialize_message(&msg, &serialized);
    impl_->joint_cmd_pub->publish(serialized);
#else
    impl_->joint_cmd_pub->publish(msg);
#endif
}

void HardwareTransport::SpinSome() {
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(impl_->node);
    exec.spin_some();
}

void HardwareTransport::Spin() {
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(impl_->node);
    exec.spin();
}

}  // namespace s10_ros2
