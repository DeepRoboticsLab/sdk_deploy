/**
 * @file dds_ros2_node.cpp
 * @brief Single zero-Eigen ROS 2 endpoint TU using official rclcpp APIs.
 *
 * On ROS 2 Humble / Jazzy (where rclcpp::GenericSubscription & GenericPublisher
 * are precompiled inside librclcpp.so), uses official create_generic_subscription /
 * create_generic_publisher + rclcpp::Serialization<MsgT> to preserve 100% identical
 * ROS 2 topic names, types, QoS, and wire serialization while avoiding 5x redundant
 * typed Subscription<MsgT> template explosions (~42 CPU-sec saved).
 * Automatically falls back to typed rclcpp factories on older ROS 2 Foxy.
 */
#include "hardware/dds_ros2_endpoints.hpp"

#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/utilities.hpp"

#include "drdds/msg/battery_data.hpp"
#include "drdds/msg/imu_data.hpp"
#include "drdds/msg/joints_data.hpp"
#include "drdds/msg/joints_data_cmd.hpp"
#include "drdds/msg/steer.hpp"
#include "std_msgs/msg/string.hpp"

#if defined(__has_include)
#if __has_include("rclcpp/generic_subscription.hpp") && __has_include("rclcpp/generic_publisher.hpp")
#define S10_USE_RCLCPP_GENERIC_API 1
#include "rclcpp/generic_publisher.hpp"
#include "rclcpp/generic_subscription.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#endif
#endif

#ifndef S10_USE_RCLCPP_GENERIC_API
#include "rclcpp/publisher_factory.hpp"
#include "rclcpp/subscription_factory.hpp"
#endif

namespace s10_ros2 {

std::shared_ptr<rclcpp::Node> CreateNode(const std::string& name) {
    return std::make_shared<rclcpp::Node>(name);
}

void SpinNode(const std::shared_ptr<rclcpp::Node>& node) {
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    exec.spin();
}

void SpinSomeNode(const std::shared_ptr<rclcpp::Node>& node) {
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    exec.spin_some();
}

bool IsRosOk() {
    return rclcpp::ok();
}

#ifdef S10_USE_RCLCPP_GENERIC_API

struct JointsCmdPublisherHandle {
    rclcpp::GenericPublisher::SharedPtr pub;
    rclcpp::Serialization<drdds::msg::JointsDataCmd> serializer;
    drdds::msg::JointsDataCmd msg;
    rclcpp::SerializedMessage serialized_msg;
};

std::shared_ptr<JointsCmdPublisherHandle> CreateJointsCmdPublisher(
    const std::shared_ptr<rclcpp::Node>& node) {
    auto holder = std::make_shared<JointsCmdPublisherHandle>();
    holder->pub = node->create_generic_publisher(
        "/JOINTS_CMD", "drdds/msg/JointsDataCmd", rclcpp::QoS(10));
    return holder;
}

void PublishJointsCmd(
    const std::shared_ptr<JointsCmdPublisherHandle>& handle,
    const JointCmdItem* items,
    int dof_num) {
    auto& msg = handle->msg;
    for (int i = 0; i < dof_num; ++i) {
        msg.data.joints_data[i].position = items[i].position;
        msg.data.joints_data[i].velocity = items[i].velocity;
        msg.data.joints_data[i].torque = items[i].torque;
        msg.data.joints_data[i].kp = items[i].kp;
        msg.data.joints_data[i].kd = items[i].kd;
        msg.data.joints_data[i].control_word = items[i].control_word;
    }
    handle->serializer.serialize_message(&msg, &handle->serialized_msg);
    handle->pub->publish(handle->serialized_msg);
}

std::shared_ptr<rclcpp::SubscriptionBase> CreateJointsDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    int dof_num,
    std::function<void(const JointsDataSample&)> cb) {
    auto ser = std::make_shared<rclcpp::Serialization<drdds::msg::JointsData>>();
    return node->create_generic_subscription(
        "/JOINTS_DATA",
        "drdds/msg/JointsData",
        rclcpp::QoS(10).best_effort(),
        [dof_num, ser, callback = std::move(cb)](std::shared_ptr<rclcpp::SerializedMessage> raw) {
            drdds::msg::JointsData msg;
            ser->deserialize_message(raw.get(), &msg);
            JointsDataSample sample;
            sample.count = dof_num;
            for (int i = 0; i < dof_num; ++i) {
                sample.position[i] = msg.data.joints_data[i].position;
                sample.velocity[i] = msg.data.joints_data[i].velocity;
                sample.torque[i] = msg.data.joints_data[i].torque;
                sample.motion_temp[i] = static_cast<float>(msg.data.joints_data[i].motion_temp);
                sample.driver_temp[i] = static_cast<float>(msg.data.joints_data[i].driver_temp);
                sample.status_word[i] = msg.data.joints_data[i].status_word;
            }
            sample.stamp_sec = rclcpp::Time(msg.header.stamp).seconds();
            callback(sample);
        });
}

std::shared_ptr<rclcpp::SubscriptionBase> CreateImuDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    std::function<void(const ImuDataSample&)> cb) {
    auto ser = std::make_shared<rclcpp::Serialization<drdds::msg::ImuData>>();
    return node->create_generic_subscription(
        "/IMU_DATA",
        "drdds/msg/ImuData",
        rclcpp::SensorDataQoS(),
        [ser, callback = std::move(cb)](std::shared_ptr<rclcpp::SerializedMessage> raw) {
            drdds::msg::ImuData msg;
            ser->deserialize_message(raw.get(), &msg);
            ImuDataSample sample;
            sample.roll = msg.data.roll;
            sample.pitch = msg.data.pitch;
            sample.yaw = msg.data.yaw;
            sample.acc_x = msg.data.acc_x;
            sample.acc_y = msg.data.acc_y;
            sample.acc_z = msg.data.acc_z;
            sample.omega_x = msg.data.omega_x;
            sample.omega_y = msg.data.omega_y;
            sample.omega_z = msg.data.omega_z;
            sample.stamp_sec = rclcpp::Time(msg.header.stamp).seconds();
            callback(sample);
        });
}

std::shared_ptr<rclcpp::SubscriptionBase> CreateBatteryDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    std::function<void(const BatteryDataSample&)> cb) {
    auto ser = std::make_shared<rclcpp::Serialization<drdds::msg::BatteryData>>();
    return node->create_generic_subscription(
        "/BATTERY_DATA",
        "drdds/msg/BatteryData",
        rclcpp::QoS(10),
        [ser, callback = std::move(cb)](std::shared_ptr<rclcpp::SerializedMessage> raw) {
            drdds::msg::BatteryData msg;
            ser->deserialize_message(raw.get(), &msg);
            BatteryDataSample sample;
            sample.battery_level = static_cast<uint8_t>(msg.data[0].battery_level);
            callback(sample);
        });
}

std::shared_ptr<rclcpp::SubscriptionBase> CreateSteerSubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    std::function<void(const SteerSample&)> cb) {
    auto ser = std::make_shared<rclcpp::Serialization<drdds::msg::Steer>>();
    return node->create_generic_subscription(
        "/STEER",
        "drdds/msg/Steer",
        rclcpp::QoS(10),
        [ser, callback = std::move(cb)](std::shared_ptr<rclcpp::SerializedMessage> raw) {
            drdds::msg::Steer msg;
            ser->deserialize_message(raw.get(), &msg);
            SteerSample sample;
            sample.x = msg.data.x;
            sample.y = msg.data.y;
            sample.yaw = msg.data.yaw;
            callback(sample);
        });
}

std::shared_ptr<rclcpp::SubscriptionBase> CreateKeySubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    std::function<void(const std::string&)> cb) {
    auto ser = std::make_shared<rclcpp::Serialization<std_msgs::msg::String>>();
    return node->create_generic_subscription(
        "/GAMEPAD_KEY",
        "std_msgs/msg/String",
        rclcpp::QoS(10),
        [ser, callback = std::move(cb)](std::shared_ptr<rclcpp::SerializedMessage> raw) {
            std_msgs::msg::String msg;
            ser->deserialize_message(raw.get(), &msg);
            callback(msg.data);
        });
}

#else  // Fallback for ROS 2 Foxy (pre-GenericSubscription)

struct JointsCmdPublisherHandle {
    rclcpp::Publisher<drdds::msg::JointsDataCmd>::SharedPtr pub;
};

std::shared_ptr<JointsCmdPublisherHandle> CreateJointsCmdPublisher(
    const std::shared_ptr<rclcpp::Node>& node) {
    auto holder = std::make_shared<JointsCmdPublisherHandle>();
    holder->pub = node->create_publisher<drdds::msg::JointsDataCmd>("/JOINTS_CMD", rclcpp::QoS(10));
    return holder;
}

void PublishJointsCmd(
    const std::shared_ptr<JointsCmdPublisherHandle>& handle,
    const JointCmdItem* items,
    int dof_num) {
    auto msg = drdds::msg::JointsDataCmd();
    for (int i = 0; i < dof_num; ++i) {
        msg.data.joints_data[i].position = items[i].position;
        msg.data.joints_data[i].velocity = items[i].velocity;
        msg.data.joints_data[i].torque = items[i].torque;
        msg.data.joints_data[i].kp = items[i].kp;
        msg.data.joints_data[i].kd = items[i].kd;
        msg.data.joints_data[i].control_word = items[i].control_word;
    }
    handle->pub->publish(msg);
}

std::shared_ptr<rclcpp::SubscriptionBase> CreateJointsDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    int dof_num,
    std::function<void(const JointsDataSample&)> cb) {
    return node->create_subscription<drdds::msg::JointsData>(
        "/JOINTS_DATA", rclcpp::QoS(10).best_effort(),
        [dof_num, callback = std::move(cb)](const drdds::msg::JointsData::SharedPtr msg) {
            JointsDataSample sample;
            sample.count = dof_num;
            for (int i = 0; i < dof_num; ++i) {
                sample.position[i] = msg->data.joints_data[i].position;
                sample.velocity[i] = msg->data.joints_data[i].velocity;
                sample.torque[i] = msg->data.joints_data[i].torque;
                sample.motion_temp[i] = static_cast<float>(msg->data.joints_data[i].motion_temp);
                sample.driver_temp[i] = static_cast<float>(msg->data.joints_data[i].driver_temp);
                sample.status_word[i] = msg->data.joints_data[i].status_word;
            }
            sample.stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
            callback(sample);
        });
}

std::shared_ptr<rclcpp::SubscriptionBase> CreateImuDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    std::function<void(const ImuDataSample&)> cb) {
    return node->create_subscription<drdds::msg::ImuData>(
        "/IMU_DATA", rclcpp::SensorDataQoS(),
        [callback = std::move(cb)](const drdds::msg::ImuData::SharedPtr msg) {
            ImuDataSample sample;
            sample.roll = msg->data.roll;
            sample.pitch = msg->data.pitch;
            sample.yaw = msg->data.yaw;
            sample.acc_x = msg->data.acc_x;
            sample.acc_y = msg->data.acc_y;
            sample.acc_z = msg->data.acc_z;
            sample.omega_x = msg->data.omega_x;
            sample.omega_y = msg->data.omega_y;
            sample.omega_z = msg->data.omega_z;
            sample.stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
            callback(sample);
        });
}

std::shared_ptr<rclcpp::SubscriptionBase> CreateBatteryDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    std::function<void(const BatteryDataSample&)> cb) {
    return node->create_subscription<drdds::msg::BatteryData>(
        "/BATTERY_DATA", rclcpp::QoS(10),
        [callback = std::move(cb)](const drdds::msg::BatteryData::SharedPtr msg) {
            BatteryDataSample sample;
            sample.battery_level = static_cast<uint8_t>(msg->data[0].battery_level);
            callback(sample);
        });
}

std::shared_ptr<rclcpp::SubscriptionBase> CreateSteerSubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    std::function<void(const SteerSample&)> cb) {
    return node->create_subscription<drdds::msg::Steer>(
        "/STEER", rclcpp::QoS(10),
        [callback = std::move(cb)](const drdds::msg::Steer::SharedPtr msg) {
            SteerSample sample;
            sample.x = msg->data.x;
            sample.y = msg->data.y;
            sample.yaw = msg->data.yaw;
            callback(sample);
        });
}

std::shared_ptr<rclcpp::SubscriptionBase> CreateKeySubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    std::function<void(const std::string&)> cb) {
    return node->create_subscription<std_msgs::msg::String>(
        "/GAMEPAD_KEY", rclcpp::QoS(10),
        [callback = std::move(cb)](const std_msgs::msg::String::SharedPtr msg) {
            callback(msg->data);
        });
}

#endif

}  // namespace s10_ros2
