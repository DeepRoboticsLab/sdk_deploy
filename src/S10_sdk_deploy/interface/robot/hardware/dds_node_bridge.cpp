// Pure ROS 2 / rclcpp transport TU (zero Eigen headers):
// compiles real rclcpp::Node, rclcpp::PublisherBase/SubscriptionBase bound
// directly to link-time rosidl_typesupport_cpp::get_message_type_support_handle<T>(),
// and rclcpp::Serialization<T> against official drdds/msg/*.hpp and std_msgs/msg/string.hpp.
// Avoids ament_index_cpp / dlopen lookup so rl_deploy works both with and without
// sourcing install/setup.bash on ROS 2 Humble and Jazzy.
#include "hardware/dds_node_bridge.hpp"

#include <rcl/publisher.h>
#include <rcl/subscription.h>
#include <rcutils/error_handling.h>

#include <rclcpp/exceptions.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_interfaces/node_topics_interface.hpp>
#include <rclcpp/publisher_base.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/subscription_base.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/utilities.hpp>
#include <rclcpp/version.h>

#include <rosidl_typesupport_cpp/message_type_support.hpp>

#include "drdds/msg/battery_data.hpp"
#include "drdds/msg/imu_data.hpp"
#include "drdds/msg/joints_data.hpp"
#include "drdds/msg/joints_data_cmd.hpp"
#include "drdds/msg/steer.hpp"
#include "std_msgs/msg/string.hpp"

#include <stdexcept>
#include <utility>

namespace dds_bridge {

namespace {

class TypedSerializedPublisher : public rclcpp::PublisherBase {
public:
    TypedSerializedPublisher(
        rclcpp::node_interfaces::NodeBaseInterface* node_base,
        const std::string& topic_name,
        const rosidl_message_type_support_t& ts_handle,
        const rclcpp::QoS& qos)
        : rclcpp::PublisherBase(
              node_base,
              topic_name,
              ts_handle,
              MakePubOptions(qos)
#if RCLCPP_VERSION_GTE(21, 0, 0)
                  ,
              rclcpp::PublisherEventCallbacks{},
              true
#endif
          ) {
    }

    void PublishSerialized(const rclcpp::SerializedMessage& msg) {
        const rcl_ret_t ret = rcl_publish_serialized_message(
            get_publisher_handle().get(),
            &msg.get_rcl_serialized_message(),
            nullptr);
        if (ret != RCL_RET_OK) {
            rclcpp::exceptions::throw_from_rcl_error(ret, "failed to publish serialized message");
        }
    }

private:
    static rcl_publisher_options_t MakePubOptions(const rclcpp::QoS& qos) {
        rcl_publisher_options_t opts = rcl_publisher_get_default_options();
        opts.qos = qos.get_rmw_qos_profile();
        return opts;
    }
};

class TypedSerializedSubscription : public rclcpp::SubscriptionBase {
public:
    TypedSerializedSubscription(
        rclcpp::node_interfaces::NodeBaseInterface* node_base,
        const rosidl_message_type_support_t& ts_handle,
        const std::string& topic_name,
        const rclcpp::QoS& qos,
        std::function<void(const rclcpp::SerializedMessage&)> callback)
        : rclcpp::SubscriptionBase(
              node_base,
              ts_handle,
              topic_name,
              MakeSubOptions(qos),
#if RCLCPP_VERSION_GTE(21, 0, 0)
              rclcpp::SubscriptionEventCallbacks{},
              true,
              rclcpp::DeliveredMessageKind::SERIALIZED_MESSAGE
#else
              true
#endif
              ),
          callback_(std::move(callback)) {
    }

    std::shared_ptr<void> create_message() override {
        return create_serialized_message();
    }

    std::shared_ptr<rclcpp::SerializedMessage> create_serialized_message() override {
        return std::make_shared<rclcpp::SerializedMessage>();
    }

    void handle_message(
        std::shared_ptr<void>& message,
        const rclcpp::MessageInfo& message_info) override {
        auto serialized = std::static_pointer_cast<rclcpp::SerializedMessage>(message);
        handle_serialized_message(serialized, message_info);
    }

    void handle_serialized_message(
        const std::shared_ptr<rclcpp::SerializedMessage>& serialized_message,
        const rclcpp::MessageInfo&) override {
        if (callback_ && serialized_message) {
            callback_(*serialized_message);
        }
    }

    void handle_loaned_message(void*, const rclcpp::MessageInfo&) override {
        throw std::runtime_error("loaned messages are not supported by TypedSerializedSubscription");
    }

    void return_message(std::shared_ptr<void>& message) override {
        message.reset();
    }

    void return_serialized_message(std::shared_ptr<rclcpp::SerializedMessage>& message) override {
        message.reset();
    }

#if RCLCPP_VERSION_GTE(21, 0, 0)
    rclcpp::dynamic_typesupport::DynamicMessageType::SharedPtr
    get_shared_dynamic_message_type() override {
        throw std::runtime_error("dynamic typesupport is not supported by TypedSerializedSubscription");
    }

    rclcpp::dynamic_typesupport::DynamicMessage::SharedPtr
    get_shared_dynamic_message() override {
        throw std::runtime_error("dynamic typesupport is not supported by TypedSerializedSubscription");
    }

    rclcpp::dynamic_typesupport::DynamicSerializationSupport::SharedPtr
    get_shared_dynamic_serialization_support() override {
        throw std::runtime_error("dynamic typesupport is not supported by TypedSerializedSubscription");
    }

    rclcpp::dynamic_typesupport::DynamicMessage::SharedPtr
    create_dynamic_message() override {
        throw std::runtime_error("dynamic typesupport is not supported by TypedSerializedSubscription");
    }

    void return_dynamic_message(
        rclcpp::dynamic_typesupport::DynamicMessage::SharedPtr&) override {
        throw std::runtime_error("dynamic typesupport is not supported by TypedSerializedSubscription");
    }

    void handle_dynamic_message(
        const rclcpp::dynamic_typesupport::DynamicMessage::SharedPtr&,
        const rclcpp::MessageInfo&) override {
        throw std::runtime_error("dynamic typesupport is not supported by TypedSerializedSubscription");
    }
#endif

private:
    static rcl_subscription_options_t MakeSubOptions(const rclcpp::QoS& qos) {
        rcl_subscription_options_t opts = rcl_subscription_get_default_options();
        opts.qos = qos.get_rmw_qos_profile();
        return opts;
    }

    std::function<void(const rclcpp::SerializedMessage&)> callback_;
};

template <typename MsgT>
std::shared_ptr<TypedSerializedPublisher> CreateTypedPublisher(
    const std::shared_ptr<rclcpp::Node>& node,
    const std::string& topic_name,
    const rclcpp::QoS& qos) {
    auto topics = node->get_node_topics_interface();
    auto pub = std::make_shared<TypedSerializedPublisher>(
        topics->get_node_base_interface(),
        topic_name,
        *rosidl_typesupport_cpp::get_message_type_support_handle<MsgT>(),
        qos);
    topics->add_publisher(pub, nullptr);
    rcutils_reset_error();
    return pub;
}

template <typename MsgT>
std::shared_ptr<TypedSerializedSubscription> CreateTypedSubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    const std::string& topic_name,
    const rclcpp::QoS& qos,
    std::function<void(const rclcpp::SerializedMessage&)> callback) {
    auto topics = node->get_node_topics_interface();
    auto sub = std::make_shared<TypedSerializedSubscription>(
        topics->get_node_base_interface(),
        *rosidl_typesupport_cpp::get_message_type_support_handle<MsgT>(),
        topic_name,
        qos,
        std::move(callback));
    topics->add_subscription(sub, nullptr);
    rcutils_reset_error();
    return sub;
}

}  // namespace

void RuntimeInit(int argc, const char* const* argv) {
    rclcpp::init(argc, argv);
}

void RuntimeShutdown() {
    rclcpp::shutdown();
}

bool RuntimeOk() {
    return rclcpp::ok();
}

void Spin(const std::shared_ptr<rclcpp::Node>& node) {
    if (!rclcpp::ok()) {
        return;
    }
    try {
        rclcpp::spin(node);
    } catch (const rclcpp::exceptions::RCLError&) {
        if (rclcpp::ok()) {
            throw;
        }
    }
}

void SpinSome(const std::shared_ptr<rclcpp::Node>& node) {
    if (!rclcpp::ok()) {
        return;
    }
    try {
        rclcpp::spin_some(node);
    } catch (const rclcpp::exceptions::RCLError&) {
        if (rclcpp::ok()) {
            throw;
        }
    }
}

std::shared_ptr<rclcpp::Node> CreateNode(const std::string& name) {
    return std::make_shared<rclcpp::Node>(name);
}

struct RobotTransport::Impl {
    std::shared_ptr<TypedSerializedPublisher> joint_cmd_pub_;
    std::shared_ptr<TypedSerializedSubscription> joint_data_sub_;
    std::shared_ptr<TypedSerializedSubscription> imu_data_sub_;
    std::shared_ptr<TypedSerializedSubscription> health_data_sub_;

    rclcpp::Serialization<drdds::msg::JointsDataCmd> cmd_ser_;
    rclcpp::Serialization<drdds::msg::JointsData> joints_ser_;
    rclcpp::Serialization<drdds::msg::ImuData> imu_ser_;
    rclcpp::Serialization<drdds::msg::BatteryData> bat_ser_;
};

RobotTransport::RobotTransport(
    const std::shared_ptr<rclcpp::Node>& node,
    int dof_num,
    std::function<void(const JointStateSample&)> on_joints,
    std::function<void(const ImuSample&)> on_imu,
    std::function<void(const BatterySample&)> on_battery)
    : impl_(std::make_unique<Impl>()) {
    impl_->joint_cmd_pub_ = CreateTypedPublisher<drdds::msg::JointsDataCmd>(
        node, "/JOINTS_CMD", rclcpp::QoS(10));

    Impl* raw_impl = impl_.get();
    const int n = dof_num < kMaxDof ? dof_num : kMaxDof;

    impl_->joint_data_sub_ = CreateTypedSubscription<drdds::msg::JointsData>(
        node, "/JOINTS_DATA", rclcpp::QoS(10).best_effort(),
        [raw_impl, n, cb = std::move(on_joints)](const rclcpp::SerializedMessage& raw) {
            drdds::msg::JointsData msg;
            raw_impl->joints_ser_.deserialize_message(&raw, &msg);
            JointStateSample s{};
            for (int i = 0; i < n; ++i) {
                s.position[i] = msg.data.joints_data[i].position;
                s.velocity[i] = msg.data.joints_data[i].velocity;
                s.torque[i] = msg.data.joints_data[i].torque;
                s.motion_temp[i] = msg.data.joints_data[i].motion_temp;
                s.driver_temp[i] = msg.data.joints_data[i].driver_temp;
                s.status_word[i] = msg.data.joints_data[i].status_word;
            }
            s.stamp_sec = rclcpp::Time(msg.header.stamp).seconds();
            cb(s);
        });

    impl_->imu_data_sub_ = CreateTypedSubscription<drdds::msg::ImuData>(
        node, "/IMU_DATA", rclcpp::SensorDataQoS(),
        [raw_impl, cb = std::move(on_imu)](const rclcpp::SerializedMessage& raw) {
            drdds::msg::ImuData msg;
            raw_impl->imu_ser_.deserialize_message(&raw, &msg);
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
            cb(s);
        });

    impl_->health_data_sub_ = CreateTypedSubscription<drdds::msg::BatteryData>(
        node, "/BATTERY_DATA", rclcpp::QoS(10),
        [raw_impl, cb = std::move(on_battery)](const rclcpp::SerializedMessage& raw) {
            drdds::msg::BatteryData msg;
            raw_impl->bat_ser_.deserialize_message(&raw, &msg);
            BatterySample s{};
            s.battery_level = msg.data[0].battery_level;
            cb(s);
        });
}

RobotTransport::~RobotTransport() = default;

void RobotTransport::PublishJointsCmd(const JointCmdSample& cmd, int dof_num) {
    if (!rclcpp::ok() || !impl_->joint_cmd_pub_) {
        return;
    }
    drdds::msg::JointsDataCmd msg;
    const int n = dof_num < kMaxDof ? dof_num : kMaxDof;
    for (int i = 0; i < n; ++i) {
        msg.data.joints_data[i].position = cmd.position[i];
        msg.data.joints_data[i].velocity = cmd.velocity[i];
        msg.data.joints_data[i].torque = cmd.torque[i];
        msg.data.joints_data[i].kp = cmd.kp[i];
        msg.data.joints_data[i].kd = cmd.kd[i];
        msg.data.joints_data[i].control_word = cmd.control_word[i];
    }
    rclcpp::SerializedMessage serialized;
    impl_->cmd_ser_.serialize_message(&msg, &serialized);
    try {
        impl_->joint_cmd_pub_->PublishSerialized(serialized);
    } catch (const rclcpp::exceptions::RCLError&) {
        if (rclcpp::ok()) {
            throw;
        }
    }
}

struct CommandTransport::Impl {
    std::shared_ptr<TypedSerializedSubscription> steer_sub_;
    std::shared_ptr<TypedSerializedSubscription> key_sub_;
    rclcpp::Serialization<drdds::msg::Steer> steer_ser_;
    rclcpp::Serialization<std_msgs::msg::String> key_ser_;
};

CommandTransport::CommandTransport() : impl_(std::make_unique<Impl>()) {}
CommandTransport::~CommandTransport() { Stop(); }

void CommandTransport::Start(
    const std::shared_ptr<rclcpp::Node>& node,
    std::function<void(const SteerSample&)> on_steer,
    std::function<void(const std::string&)> on_key) {
    Impl* raw_impl = impl_.get();

    impl_->steer_sub_ = CreateTypedSubscription<drdds::msg::Steer>(
        node, "/STEER", rclcpp::QoS(10),
        [raw_impl, cb = std::move(on_steer)](const rclcpp::SerializedMessage& raw) {
            drdds::msg::Steer msg;
            raw_impl->steer_ser_.deserialize_message(&raw, &msg);
            SteerSample s{msg.data.x, msg.data.y, msg.data.yaw};
            cb(s);
        });

    impl_->key_sub_ = CreateTypedSubscription<std_msgs::msg::String>(
        node, "/GAMEPAD_KEY", rclcpp::QoS(10),
        [raw_impl, cb = std::move(on_key)](const rclcpp::SerializedMessage& raw) {
            std_msgs::msg::String msg;
            raw_impl->key_ser_.deserialize_message(&raw, &msg);
            cb(msg.data);
        });
}

void CommandTransport::Stop() {
    if (impl_->steer_sub_) impl_->steer_sub_.reset();
    if (impl_->key_sub_) impl_->key_sub_.reset();
}

}  // namespace dds_bridge
