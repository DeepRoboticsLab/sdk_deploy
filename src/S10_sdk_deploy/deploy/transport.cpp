// Bind the control library to generated ROS 2 types only at final link time.
#include "../interface/robot/transport.hpp"
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <drdds/msg/joints_data_cmd.h>
#include <drdds/msg/joints_data.h>
#include <drdds/msg/imu_data.h>
#include <drdds/msg/battery_data.h>
#include <drdds/msg/steer.h>
#include <std_msgs/msg/string.h>
#include <atomic>
#include <csignal>
#include <cstdio>
#include <stdexcept>

namespace s10 {
namespace {
std::atomic<bool> active{true};
static_assert(std::atomic<bool>::is_always_lock_free);
void stop(int) { active.store(false); }

void check(rcl_ret_t rc) {
    if (rc == RCL_RET_OK) return;
    std::string message = rcl_get_error_string().str;
    rcl_reset_error();
    throw std::runtime_error(message);
}

void cleanup(rcl_ret_t rc) noexcept {
    if (rc != RCL_RET_OK) {
        std::fprintf(stderr, "ROS cleanup: %s\n", rcl_get_error_string().str);
        rcl_reset_error();
    }
}

double seconds(const builtin_interfaces__msg__Time& t) {
    return t.sec + t.nanosec * 1e-9;
}

class RosTransport final : public Transport {
    Feedback& feedback;
    Remote* remote = nullptr;
    rcl_context_t context = rcl_get_zero_initialized_context();
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_publisher_t publisher = rcl_get_zero_initialized_publisher();
    rcl_wait_set_t ready = rcl_get_zero_initialized_wait_set();
    rcl_subscription_t inputs[5]{};
    size_t count = 0;
    drdds__msg__BatteryData health{};
    std_msgs__msg__String key{};

    void subscribe(const char *name, const rosidl_message_type_support_t *type,
                   rmw_qos_profile_t qos = rmw_qos_profile_default) {
        auto options = rcl_subscription_get_default_options();
        options.qos = qos;
        inputs[count] = rcl_get_zero_initialized_subscription();
        check(rcl_subscription_init(&inputs[count], &node, type, name, &options));
        ++count;
    }

    bool take(size_t index, void* data) {
        if (!ready.subscriptions[index]) return false;
        auto result = rcl_take(&inputs[index], data, nullptr, nullptr);
        if (result == RCL_RET_SUBSCRIPTION_TAKE_FAILED) return false;
        check(result);
        return true;
    }

public:
    explicit RosTransport(Feedback& receiver) : feedback(receiver) {}
    void start() {
        auto allocator = rcl_get_default_allocator();
        auto options = rcl_get_zero_initialized_init_options();
        check(rcl_init_options_init(&options, allocator));
        auto result = rcl_init(0, nullptr, &options, &context);
        cleanup(rcl_init_options_fini(&options));
        check(result);
        auto node_opts = rcl_node_get_default_options();
        check(rcl_node_init(&node, "rl_deploy", "", &context, &node_opts));
        auto pub_opts = rcl_publisher_get_default_options();
        check(rcl_publisher_init(&publisher, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, JointsDataCmd), "/JOINTS_CMD", &pub_opts));
        auto joint_qos = rmw_qos_profile_sensor_data;
        joint_qos.depth = 10;
        subscribe("/JOINTS_DATA", ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, JointsData), joint_qos);
        subscribe("/IMU_DATA", ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, ImuData), rmw_qos_profile_sensor_data);
        subscribe("/BATTERY_DATA", ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, BatteryData));
        if (!drdds__msg__BatteryData__init(&health) || !std_msgs__msg__String__init(&key))
            throw std::bad_alloc();
        check(rcl_wait_set_init(&ready, 5, 0, 0, 0, 0, 0, &context, allocator));
    }

    ~RosTransport() override {
        if (ready.impl) cleanup(rcl_wait_set_fini(&ready));
        std_msgs__msg__String__fini(&key);
        drdds__msg__BatteryData__fini(&health);
        while (count) cleanup(rcl_subscription_fini(&inputs[--count], &node));
        if (publisher.impl) cleanup(rcl_publisher_fini(&publisher, &node));
        if (node.impl) cleanup(rcl_node_fini(&node));
        if (rcl_context_is_valid(&context)) cleanup(rcl_shutdown(&context));
        cleanup(rcl_context_fini(&context));
    }

    // Registration changes occur before spinning or after the control loop joins.
    void setRemote(Remote* receiver) override {
        if (receiver && !remote) {
            subscribe("/STEER", ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, Steer));
            subscribe("/GAMEPAD_KEY", ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String));
        } else if (!receiver) {
            while (count > 3) cleanup(rcl_subscription_fini(&inputs[--count], &node));
        }
        remote = receiver;
    }

    void publish(const Command (&data)[16]) override {
        drdds__msg__JointsDataCmd message{};
        for (int i = 0; i < 16; ++i) {
            auto& out = message.data.joints_data[i];
            out.position = data[i].position;
            out.velocity = data[i].velocity;
            out.torque = data[i].torque;
            out.kp = data[i].kp;
            out.kd = data[i].kd;
            out.control_word = data[i].control_word;
        }
        check(rcl_publish(&publisher, &message, nullptr));
    }

    void poll(bool wait) override {
        check(rcl_wait_set_clear(&ready));
        for (size_t i = 0; i < count; ++i)
            check(rcl_wait_set_add_subscription(&ready, &inputs[i], nullptr));
        // Data wakes the wait set immediately. Bound idle shutdown latency.
        auto result = rcl_wait(&ready, wait ? 20000000 : 0);
        if (result == RCL_RET_TIMEOUT) return;
        check(result);
        drdds__msg__JointsData joints{};
        if (take(0, &joints)) {
            Joint data[16];
            for (int i = 0; i < 16; ++i) {
                const auto& j = joints.data.joints_data[i];
                data[i] = {j.position, j.velocity, j.torque, j.motion_temp, j.driver_temp, j.status_word};
            }
            feedback.joints(data, seconds(joints.header.stamp));
        }
        drdds__msg__ImuData imu{};
        if (take(1, &imu)) {
            const auto& d = imu.data;
            feedback.imu({d.roll, d.pitch, d.yaw, d.acc_x, d.acc_y, d.acc_z,
                          d.omega_x, d.omega_y, d.omega_z}, seconds(imu.header.stamp));
        }
        if (take(2, &health) && health.data.size) feedback.battery(health.data.data[0].battery_level);
        if (remote) {
            drdds__msg__Steer axes{};
            if (take(3, &axes)) remote->steer(axes.data.x, axes.data.y, axes.data.yaw);
            if (take(4, &key)) remote->key(std::string(key.data.data, key.data.size));
        }
    }
};
}  // namespace

std::shared_ptr<Transport> connect(Feedback& receiver) {
    auto transport = std::make_shared<RosTransport>(receiver);
    transport->start();
    return transport;
}

bool running() { return active.load(); }
void initialize() {
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
}
}  // namespace s10
