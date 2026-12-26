#include "hardware/ros2_transport.hpp"

#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rmw/qos_profiles.h>
#include <rmw/rmw.h>
#include <rosidl_runtime_c/message_type_support_struct.h>

#include "drdds/msg/battery_data.h"
#include "drdds/msg/imu_data.h"
#include "drdds/msg/joints_data.h"
#include "drdds/msg/joints_data_cmd.h"
#include "drdds/msg/steer.h"
#include "std_msgs/msg/string.h"

#include <atomic>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <vector>

namespace s10_ros2 {

namespace {
rcl_context_t g_context = rcl_get_zero_initialized_context();
std::atomic<bool> g_initialized{false};
std::mutex g_ctx_mutex;

inline double StampToSeconds(const builtin_interfaces__msg__Time& t) {
    return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9;
}

inline void EnsureContextInitialized() {
    if (g_initialized.load(std::memory_order_acquire)) {
        return;
    }
    Init(0, nullptr);
}
}  // namespace

void Init(int argc, char** argv) {
    std::lock_guard<std::mutex> lock(g_ctx_mutex);
    if (g_initialized.load(std::memory_order_relaxed) && rcl_context_is_valid(&g_context)) {
        return;
    }
    g_context = rcl_get_zero_initialized_context();
    rcl_init_options_t init_opts = rcl_get_zero_initialized_init_options();
    rcl_allocator_t alloc = rcl_get_default_allocator();
    if (rcl_init_options_init(&init_opts, alloc) != RCL_RET_OK) {
        std::fprintf(stderr, "[s10_ros2] rcl_init_options_init failed: %s\n", rcl_get_error_string().str);
        rcl_reset_error();
        return;
    }
    rcl_ret_t rc = rcl_init(argc, argv, &init_opts, &g_context);
    (void)rcl_init_options_fini(&init_opts);
    if (rc != RCL_RET_OK) {
        std::fprintf(stderr, "[s10_ros2] rcl_init failed: %s\n", rcl_get_error_string().str);
        rcl_reset_error();
        return;
    }
    g_initialized.store(true, std::memory_order_release);
}

void Shutdown() {
    std::lock_guard<std::mutex> lock(g_ctx_mutex);
    if (g_initialized.load(std::memory_order_relaxed)) {
        if (rcl_context_is_valid(&g_context)) {
            (void)rcl_shutdown(&g_context);
        }
        (void)rcl_context_fini(&g_context);
        g_initialized.store(false, std::memory_order_release);
    }
}

bool Ok() {
    return g_initialized.load(std::memory_order_acquire) && rcl_context_is_valid(&g_context);
}

struct HardwareTransport::Impl {
    rcl_node_t node = rcl_get_zero_initialized_node();
    bool node_valid = false;

    rcl_publisher_t joint_cmd_pub = rcl_get_zero_initialized_publisher();
    bool pub_valid = false;

    rcl_subscription_t joint_data_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t imu_data_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t health_data_sub = rcl_get_zero_initialized_subscription();
    bool hw_subs_valid = false;

    rcl_subscription_t steer_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t key_sub = rcl_get_zero_initialized_subscription();
    bool cmd_subs_valid = false;

    int dof_num = 16;
    JointsCallback on_joints;
    ImuCallback on_imu;
    BatteryCallback on_battery;
    SteerCallback on_steer;
    KeyCallback on_key;

    std::mutex sub_mutex;
    std::mutex pub_mutex;
    std::atomic<bool> stop_spin{false};

    void DestroyCommandSubsLocked() {
        if (!cmd_subs_valid) {
            return;
        }
        (void)rcl_subscription_fini(&steer_sub, &node);
        (void)rcl_subscription_fini(&key_sub, &node);
        steer_sub = rcl_get_zero_initialized_subscription();
        key_sub = rcl_get_zero_initialized_subscription();
        on_steer = nullptr;
        on_key = nullptr;
        cmd_subs_valid = false;
    }

    void SpinOnce(int64_t timeout_ns) {
        if (!Ok() || !node_valid) {
            return;
        }
        rcl_subscription_t* subs[5];
        int kinds[5];
        size_t n_subs = 0;
        {
            std::lock_guard<std::mutex> lock(sub_mutex);
            if (hw_subs_valid) {
                subs[n_subs] = &joint_data_sub; kinds[n_subs++] = 0;
                subs[n_subs] = &imu_data_sub;   kinds[n_subs++] = 1;
                subs[n_subs] = &health_data_sub; kinds[n_subs++] = 2;
            }
            if (cmd_subs_valid) {
                subs[n_subs] = &steer_sub; kinds[n_subs++] = 3;
                subs[n_subs] = &key_sub;   kinds[n_subs++] = 4;
            }
        }
        if (n_subs == 0) {
            return;
        }

        rcl_wait_set_t ws = rcl_get_zero_initialized_wait_set();
        if (rcl_wait_set_init(&ws, n_subs, 0, 0, 0, 0, 0, &g_context, rcl_get_default_allocator()) != RCL_RET_OK) {
            rcl_reset_error();
            return;
        }
        for (size_t i = 0; i < n_subs; ++i) {
            (void)rcl_wait_set_add_subscription(&ws, subs[i], nullptr);
        }
        rcl_ret_t wrc = rcl_wait(&ws, timeout_ns);
        if (wrc != RCL_RET_OK) {
            if (wrc != RCL_RET_TIMEOUT) {
                rcl_reset_error();
            }
            (void)rcl_wait_set_fini(&ws);
            return;
        }

        rmw_message_info_t msg_info = rmw_get_zero_initialized_message_info();
        for (size_t i = 0; i < n_subs; ++i) {
            if (ws.subscriptions[i] == nullptr) {
                continue;
            }
            if (kinds[i] == 0) {
                drdds__msg__JointsData msg;
                drdds__msg__JointsData__init(&msg);
                while (rcl_take(&joint_data_sub, &msg, &msg_info, nullptr) == RCL_RET_OK) {
                    if (on_joints) {
                        int count = dof_num <= 16 ? dof_num : 16;
                        RawJointSample samples[16];
                        for (int k = 0; k < count; ++k) {
                            const auto& j = msg.data.joints_data[k];
                            samples[k].position = j.position;
                            samples[k].velocity = j.velocity;
                            samples[k].torque = j.torque;
                            samples[k].motion_temp = static_cast<float>(j.motion_temp);
                            samples[k].driver_temp = static_cast<float>(j.driver_temp);
                            samples[k].status_word = j.status_word;
                        }
                        on_joints(samples, count, StampToSeconds(msg.header.stamp));
                    }
                }
                drdds__msg__JointsData__fini(&msg);
            } else if (kinds[i] == 1) {
                drdds__msg__ImuData msg;
                drdds__msg__ImuData__init(&msg);
                while (rcl_take(&imu_data_sub, &msg, &msg_info, nullptr) == RCL_RET_OK) {
                    if (on_imu) {
                        on_imu(msg.data.roll, msg.data.pitch, msg.data.yaw,
                               msg.data.acc_x, msg.data.acc_y, msg.data.acc_z,
                               msg.data.omega_x, msg.data.omega_y, msg.data.omega_z,
                               StampToSeconds(msg.header.stamp));
                    }
                }
                drdds__msg__ImuData__fini(&msg);
            } else if (kinds[i] == 2) {
                drdds__msg__BatteryData msg;
                drdds__msg__BatteryData__init(&msg);
                while (rcl_take(&health_data_sub, &msg, &msg_info, nullptr) == RCL_RET_OK) {
                    if (on_battery && msg.data.size > 0 && msg.data.data != nullptr) {
                        on_battery(static_cast<float>(msg.data.data[0].battery_level));
                    }
                }
                drdds__msg__BatteryData__fini(&msg);
            } else if (kinds[i] == 3) {
                drdds__msg__Steer msg;
                drdds__msg__Steer__init(&msg);
                while (rcl_take(&steer_sub, &msg, &msg_info, nullptr) == RCL_RET_OK) {
                    if (on_steer) {
                        on_steer(msg.data.x, msg.data.y, msg.data.yaw);
                    }
                }
                drdds__msg__Steer__fini(&msg);
            } else if (kinds[i] == 4) {
                std_msgs__msg__String msg;
                std_msgs__msg__String__init(&msg);
                while (rcl_take(&key_sub, &msg, &msg_info, nullptr) == RCL_RET_OK) {
                    if (on_key && msg.data.data != nullptr) {
                        on_key(std::string(msg.data.data, msg.data.size));
                    }
                }
                std_msgs__msg__String__fini(&msg);
            }
        }
        (void)rcl_wait_set_fini(&ws);
    }
};

HardwareTransport::HardwareTransport(const std::string& node_name)
    : impl_(std::make_unique<Impl>()) {
    EnsureContextInitialized();
    rcl_node_options_t node_opts = rcl_node_get_default_options();
    if (rcl_node_init(&impl_->node, node_name.c_str(), "", &g_context, &node_opts) == RCL_RET_OK) {
        impl_->node_valid = true;
    } else {
        std::fprintf(stderr, "[s10_ros2] rcl_node_init failed: %s\n", rcl_get_error_string().str);
        rcl_reset_error();
    }
}

HardwareTransport::~HardwareTransport() {
    impl_->stop_spin.store(true, std::memory_order_release);
    if (!impl_->node_valid) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(impl_->sub_mutex);
        impl_->DestroyCommandSubsLocked();
        if (impl_->hw_subs_valid) {
            (void)rcl_subscription_fini(&impl_->joint_data_sub, &impl_->node);
            (void)rcl_subscription_fini(&impl_->imu_data_sub, &impl_->node);
            (void)rcl_subscription_fini(&impl_->health_data_sub, &impl_->node);
            impl_->hw_subs_valid = false;
        }
    }
    {
        std::lock_guard<std::mutex> lock(impl_->pub_mutex);
        if (impl_->pub_valid) {
            (void)rcl_publisher_fini(&impl_->joint_cmd_pub, &impl_->node);
            impl_->pub_valid = false;
        }
    }
    (void)rcl_node_fini(&impl_->node);
    impl_->node_valid = false;
}

void HardwareTransport::StartHardwareTopics(int dof_num,
                                            JointsCallback on_joints,
                                            ImuCallback on_imu,
                                            BatteryCallback on_battery) {
    if (!impl_->node_valid) {
        return;
    }
    impl_->dof_num = dof_num;
    impl_->on_joints = std::move(on_joints);
    impl_->on_imu = std::move(on_imu);
    impl_->on_battery = std::move(on_battery);

    {
        std::lock_guard<std::mutex> lock(impl_->pub_mutex);
        if (!impl_->pub_valid) {
            rcl_publisher_options_t pub_opts = rcl_publisher_get_default_options();
            pub_opts.qos = rmw_qos_profile_default;
            pub_opts.qos.depth = 10;
            if (rcl_publisher_init(&impl_->joint_cmd_pub, &impl_->node,
                                   ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, JointsDataCmd),
                                   "/JOINTS_CMD", &pub_opts) == RCL_RET_OK) {
                impl_->pub_valid = true;
            } else {
                std::fprintf(stderr, "[s10_ros2] pub /JOINTS_CMD failed: %s\n", rcl_get_error_string().str);
                rcl_reset_error();
            }
        }
    }

    std::lock_guard<std::mutex> lock(impl_->sub_mutex);
    if (!impl_->hw_subs_valid) {
        rcl_subscription_options_t j_opts = rcl_subscription_get_default_options();
        j_opts.qos = rmw_qos_profile_default;
        j_opts.qos.depth = 10;
        j_opts.qos.reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;

        rcl_subscription_options_t imu_opts = rcl_subscription_get_default_options();
        imu_opts.qos = rmw_qos_profile_sensor_data;

        rcl_subscription_options_t bat_opts = rcl_subscription_get_default_options();
        bat_opts.qos = rmw_qos_profile_default;
        bat_opts.qos.depth = 10;

        bool ok1 = rcl_subscription_init(&impl_->joint_data_sub, &impl_->node,
                                         ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, JointsData),
                                         "/JOINTS_DATA", &j_opts) == RCL_RET_OK;
        bool ok2 = rcl_subscription_init(&impl_->imu_data_sub, &impl_->node,
                                         ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, ImuData),
                                         "/IMU_DATA", &imu_opts) == RCL_RET_OK;
        bool ok3 = rcl_subscription_init(&impl_->health_data_sub, &impl_->node,
                                         ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, BatteryData),
                                         "/BATTERY_DATA", &bat_opts) == RCL_RET_OK;
        impl_->hw_subs_valid = ok1 && ok2 && ok3;
        if (!impl_->hw_subs_valid) {
            std::fprintf(stderr, "[s10_ros2] hardware sub init failed: %s\n", rcl_get_error_string().str);
            rcl_reset_error();
        }
    }
}

void HardwareTransport::StartCommandTopics(SteerCallback on_steer, KeyCallback on_key) {
    if (!impl_->node_valid) {
        return;
    }
    std::lock_guard<std::mutex> lock(impl_->sub_mutex);
    impl_->DestroyCommandSubsLocked();
    impl_->on_steer = std::move(on_steer);
    impl_->on_key = std::move(on_key);

    rcl_subscription_options_t opts = rcl_subscription_get_default_options();
    opts.qos = rmw_qos_profile_default;
    opts.qos.depth = 10;

    bool ok1 = rcl_subscription_init(&impl_->steer_sub, &impl_->node,
                                     ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, Steer),
                                     "/STEER", &opts) == RCL_RET_OK;
    bool ok2 = rcl_subscription_init(&impl_->key_sub, &impl_->node,
                                     ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
                                     "/GAMEPAD_KEY", &opts) == RCL_RET_OK;
    impl_->cmd_subs_valid = ok1 && ok2;
    if (!impl_->cmd_subs_valid) {
        std::fprintf(stderr, "[s10_ros2] command sub init failed: %s\n", rcl_get_error_string().str);
        rcl_reset_error();
    }
}

void HardwareTransport::StopCommandTopics() {
    std::lock_guard<std::mutex> lock(impl_->sub_mutex);
    impl_->DestroyCommandSubsLocked();
}

void HardwareTransport::PublishJointsCmd(const RawJointCmd* cmds, int dof_num) {
    std::lock_guard<std::mutex> lock(impl_->pub_mutex);
    if (!impl_->pub_valid || cmds == nullptr) {
        return;
    }
    drdds__msg__JointsDataCmd msg;
    drdds__msg__JointsDataCmd__init(&msg);
    int count = dof_num <= 16 ? dof_num : 16;
    for (int i = 0; i < count; ++i) {
        auto& dst = msg.data.joints_data[i];
        dst.position = cmds[i].position;
        dst.velocity = cmds[i].velocity;
        dst.torque = cmds[i].torque;
        dst.kp = cmds[i].kp;
        dst.kd = cmds[i].kd;
        dst.control_word = cmds[i].control_word;
    }
    (void)rcl_publish(&impl_->joint_cmd_pub, &msg, nullptr);
    drdds__msg__JointsDataCmd__fini(&msg);
}

void HardwareTransport::SpinSome() {
    impl_->SpinOnce(0);
}

void HardwareTransport::Spin() {
    impl_->stop_spin.store(false, std::memory_order_release);
    while (Ok() && !impl_->stop_spin.load(std::memory_order_acquire)) {
        impl_->SpinOnce(10000000LL);  // 10 ms wait
    }
}

}  // namespace s10_ros2
