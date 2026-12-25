#include "dds_endpoints.hpp"

#include <rclcpp/generic_publisher.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/time.hpp>

#include "drdds/msg/battery_data.hpp"
#include "drdds/msg/imu_data.hpp"
#include "drdds/msg/joints_data.hpp"
#include "drdds/msg/joints_data_cmd.hpp"
#include "drdds/msg/steer.hpp"
#include "std_msgs/msg/string.hpp"

#include <vector>

namespace dds_endpoints {
namespace {

class JointsCmdPublisherImpl final : public JointsCmdPublisher {
public:
    explicit JointsCmdPublisherImpl(const std::shared_ptr<rclcpp::Node>& node)
        : pub_(node->create_generic_publisher("/JOINTS_CMD", "drdds/msg/JointsDataCmd", rclcpp::QoS(10))) {}

    void Publish(const JointCmdSample* samples, int dof_num) override {
        drdds::msg::JointsDataCmd msg;
        for (int i = 0; i < dof_num; ++i) {
            msg.data.joints_data[i].position = samples[i].position;
            msg.data.joints_data[i].velocity = samples[i].velocity;
            msg.data.joints_data[i].torque = samples[i].torque;
            msg.data.joints_data[i].kp = samples[i].kp;
            msg.data.joints_data[i].kd = samples[i].kd;
            msg.data.joints_data[i].control_word = samples[i].control_word;
        }
        rclcpp::SerializedMessage serialized;
        serializer_.serialize_message(&msg, &serialized);
        pub_->publish(serialized);
    }

private:
    rclcpp::Serialization<drdds::msg::JointsDataCmd> serializer_;
    rclcpp::GenericPublisher::SharedPtr pub_;
};

class JointsDataSubImpl final : public EndpointHandle {
public:
    JointsDataSubImpl(const std::shared_ptr<rclcpp::Node>& node, int dof_num,
                      std::function<void(const JointStateSample*, int, double)> cb)
        : dof_num_(dof_num), cb_(std::move(cb)), buf_(dof_num) {
        sub_ = node->create_generic_subscription(
            "/JOINTS_DATA", "drdds/msg/JointsData", rclcpp::QoS(10).best_effort(),
            [this](std::shared_ptr<const rclcpp::SerializedMessage> raw) {
                drdds::msg::JointsData msg;
                serializer_.deserialize_message(raw.get(), &msg);
                for (int i = 0; i < dof_num_; ++i) {
                    buf_[i].position = msg.data.joints_data[i].position;
                    buf_[i].velocity = msg.data.joints_data[i].velocity;
                    buf_[i].torque = msg.data.joints_data[i].torque;
                    buf_[i].motion_temp = static_cast<float>(msg.data.joints_data[i].motion_temp);
                    buf_[i].driver_temp = static_cast<float>(msg.data.joints_data[i].driver_temp);
                    buf_[i].status_word = msg.data.joints_data[i].status_word;
                }
                cb_(buf_.data(), dof_num_, rclcpp::Time(msg.header.stamp).seconds());
            });
    }

private:
    int dof_num_;
    std::function<void(const JointStateSample*, int, double)> cb_;
    std::vector<JointStateSample> buf_;
    rclcpp::Serialization<drdds::msg::JointsData> serializer_;
    rclcpp::GenericSubscription::SharedPtr sub_;
};

class ImuDataSubImpl final : public EndpointHandle {
public:
    ImuDataSubImpl(const std::shared_ptr<rclcpp::Node>& node, std::function<void(const ImuSample&)> cb)
        : cb_(std::move(cb)) {
        sub_ = node->create_generic_subscription(
            "/IMU_DATA", "drdds/msg/ImuData", rclcpp::SensorDataQoS(),
            [this](std::shared_ptr<const rclcpp::SerializedMessage> raw) {
                drdds::msg::ImuData msg;
                serializer_.deserialize_message(raw.get(), &msg);
                ImuSample s{};
                s.roll = msg.data.roll;
                s.pitch = msg.data.pitch;
                s.yaw = msg.data.yaw;
                s.acc_x = msg.data.acc_x;
                s.acc_y = msg.data.acc_y;
                s.acc_z = msg.data.acc_z;
                s.omega_x = msg.data.omega_x;
                s.omega_y = msg.data.omega_y;
                s.omega_z = msg.data.omega_z;
                s.stamp_sec = rclcpp::Time(msg.header.stamp).seconds();
                cb_(s);
            });
    }

private:
    std::function<void(const ImuSample&)> cb_;
    rclcpp::Serialization<drdds::msg::ImuData> serializer_;
    rclcpp::GenericSubscription::SharedPtr sub_;
};

class BatteryDataSubImpl final : public EndpointHandle {
public:
    BatteryDataSubImpl(const std::shared_ptr<rclcpp::Node>& node, std::function<void(uint8_t)> cb)
        : cb_(std::move(cb)) {
        sub_ = node->create_generic_subscription(
            "/BATTERY_DATA", "drdds/msg/BatteryData", rclcpp::QoS(10),
            [this](std::shared_ptr<const rclcpp::SerializedMessage> raw) {
                drdds::msg::BatteryData msg;
                serializer_.deserialize_message(raw.get(), &msg);
                cb_(static_cast<uint8_t>(msg.data[0].battery_level));
            });
    }

private:
    std::function<void(uint8_t)> cb_;
    rclcpp::Serialization<drdds::msg::BatteryData> serializer_;
    rclcpp::GenericSubscription::SharedPtr sub_;
};

class SteerSubImpl final : public EndpointHandle {
public:
    SteerSubImpl(const std::shared_ptr<rclcpp::Node>& node, std::function<void(float, float, float)> cb)
        : cb_(std::move(cb)) {
        sub_ = node->create_generic_subscription(
            "/STEER", "drdds/msg/Steer", rclcpp::QoS(10),
            [this](std::shared_ptr<const rclcpp::SerializedMessage> raw) {
                drdds::msg::Steer msg;
                serializer_.deserialize_message(raw.get(), &msg);
                cb_(msg.data.x, msg.data.y, msg.data.yaw);
            });
    }

private:
    std::function<void(float, float, float)> cb_;
    rclcpp::Serialization<drdds::msg::Steer> serializer_;
    rclcpp::GenericSubscription::SharedPtr sub_;
};

class KeySubImpl final : public EndpointHandle {
public:
    KeySubImpl(const std::shared_ptr<rclcpp::Node>& node, std::function<void(const std::string&)> cb)
        : cb_(std::move(cb)) {
        sub_ = node->create_generic_subscription(
            "/GAMEPAD_KEY", "std_msgs/msg/String", rclcpp::QoS(10),
            [this](std::shared_ptr<const rclcpp::SerializedMessage> raw) {
                std_msgs::msg::String msg;
                serializer_.deserialize_message(raw.get(), &msg);
                cb_(msg.data);
            });
    }

private:
    std::function<void(const std::string&)> cb_;
    rclcpp::Serialization<std_msgs::msg::String> serializer_;
    rclcpp::GenericSubscription::SharedPtr sub_;
};

}  // namespace

std::unique_ptr<JointsCmdPublisher> CreateJointsCmdPublisher(const std::shared_ptr<rclcpp::Node>& node) {
    return std::make_unique<JointsCmdPublisherImpl>(node);
}
std::unique_ptr<EndpointHandle> CreateJointsDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node, int dof_num,
    std::function<void(const JointStateSample*, int, double)> cb) {
    return std::make_unique<JointsDataSubImpl>(node, dof_num, std::move(cb));
}
std::unique_ptr<EndpointHandle> CreateImuDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node, std::function<void(const ImuSample&)> cb) {
    return std::make_unique<ImuDataSubImpl>(node, std::move(cb));
}
std::unique_ptr<EndpointHandle> CreateBatteryDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node, std::function<void(uint8_t)> cb) {
    return std::make_unique<BatteryDataSubImpl>(node, std::move(cb));
}
std::unique_ptr<EndpointHandle> CreateSteerSubscription(
    const std::shared_ptr<rclcpp::Node>& node, std::function<void(float, float, float)> cb) {
    return std::make_unique<SteerSubImpl>(node, std::move(cb));
}
std::unique_ptr<EndpointHandle> CreateKeySubscription(
    const std::shared_ptr<rclcpp::Node>& node, std::function<void(const std::string&)> cb) {
    return std::make_unique<KeySubImpl>(node, std::move(cb));
}

}  // namespace dds_endpoints
