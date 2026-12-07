#pragma once

#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rcutils/allocator.h>
#include <rmw/qos_profiles.h>
#include <rosidl_runtime_c/message_type_support_struct.h>

#include <atomic>
#include <csignal>
#include <cstdint>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace rcl_lite {

struct Runtime {
    rcl_context_t context = rcl_get_zero_initialized_context();
    std::atomic<bool> initialized{false};
    std::atomic<bool> stop_requested{false};
    std::atomic<int> active_nodes{0};
    std::mutex ctx_mu;

    static Runtime& Instance() {
        static Runtime rt;
        return rt;
    }

    static void SignalHandler(int) {
        Instance().stop_requested.store(true, std::memory_order_release);
    }

    void MaybeFiniContextLocked() {
        if (!initialized.load(std::memory_order_acquire) &&
            active_nodes.load(std::memory_order_acquire) == 0 &&
            context.impl != nullptr) {
            if (rcl_context_is_valid(&context)) {
                rcl_ret_t rc = rcl_shutdown(&context);
                (void)rc;
            }
            rcl_ret_t rc2 = rcl_context_fini(&context);
            (void)rc2;
            context = rcl_get_zero_initialized_context();
        }
    }

    ~Runtime() {
        std::lock_guard<std::mutex> lk(ctx_mu);
        initialized.store(false, std::memory_order_release);
        MaybeFiniContextLocked();
    }
};

inline void init(int argc, char const* const* argv) {
    auto& rt = Runtime::Instance();
    std::lock_guard<std::mutex> lk(rt.ctx_mu);
    if (rt.initialized.load()) return;
    rcl_allocator_t alloc = rcl_get_default_allocator();
    rcl_init_options_t opts = rcl_get_zero_initialized_init_options();
    if (rcl_init_options_init(&opts, alloc) != RCL_RET_OK) {
        throw std::runtime_error(std::string("rcl_init_options_init failed: ") + rcl_get_error_string().str);
    }
    rt.context = rcl_get_zero_initialized_context();
    rcl_ret_t rc = rcl_init(argc, argv, &opts, &rt.context);
    rcl_ret_t rc_opt = rcl_init_options_fini(&opts);
    (void)rc_opt;
    if (rc != RCL_RET_OK) {
        throw std::runtime_error(std::string("rcl_init failed: ") + rcl_get_error_string().str);
    }
    rt.stop_requested.store(false, std::memory_order_release);
    rt.initialized.store(true, std::memory_order_release);
    std::signal(SIGINT, Runtime::SignalHandler);
    std::signal(SIGTERM, Runtime::SignalHandler);
}

inline bool ok() {
    auto& rt = Runtime::Instance();
    return rt.initialized.load(std::memory_order_acquire) &&
           !rt.stop_requested.load(std::memory_order_acquire) &&
           rcl_context_is_valid(&rt.context);
}

inline void shutdown() {
    auto& rt = Runtime::Instance();
    std::lock_guard<std::mutex> lk(rt.ctx_mu);
    rt.stop_requested.store(true, std::memory_order_release);
    if (rt.initialized.exchange(false)) {
        if (rcl_context_is_valid(&rt.context)) {
            rcl_ret_t rc = rcl_shutdown(&rt.context);
            (void)rc;
        }
        rt.MaybeFiniContextLocked();
    }
}

class Node {
public:
    using SharedPtr = std::shared_ptr<Node>;

    struct SubEntry {
        rcl_subscription_t sub = rcl_get_zero_initialized_subscription();
        bool active = false;
        std::function<void(rcl_subscription_t*)> drain_fn;
    };

    explicit Node(const std::string& name, const std::string& ns = "") {
        auto& rt = Runtime::Instance();
        if (!rt.initialized.load()) {
            init(0, nullptr);
        }
        rcl_node_options_t opts = rcl_node_get_default_options();
        node_ = rcl_get_zero_initialized_node();
        rcl_ret_t rc = rcl_node_init(&node_, name.c_str(), ns.c_str(), &rt.context, &opts);
        if (rc != RCL_RET_OK) {
            throw std::runtime_error(std::string("rcl_node_init failed: ") + rcl_get_error_string().str);
        }
        valid_ = true;
        rt.active_nodes.fetch_add(1, std::memory_order_acq_rel);
    }

    ~Node() {
        {
            std::lock_guard<std::mutex> lk(mu_);
            for (auto& s : subs_) {
                if (s && s->active) {
                    rcl_ret_t rc = rcl_subscription_fini(&s->sub, &node_);
                    (void)rc;
                    s->active = false;
                }
            }
            subs_.clear();
            if (valid_) {
                rcl_ret_t rc = rcl_node_fini(&node_);
                (void)rc;
                valid_ = false;
            }
        }
        auto& rt = Runtime::Instance();
        std::lock_guard<std::mutex> clk(rt.ctx_mu);
        rt.active_nodes.fetch_sub(1, std::memory_order_acq_rel);
        rt.MaybeFiniContextLocked();
    }

    rcl_node_t* raw() { return &node_; }

    rcl_publisher_t CreatePublisher(const rosidl_message_type_support_t* ts,
                                    const char* topic, size_t depth = 10) {
        rcl_publisher_t pub = rcl_get_zero_initialized_publisher();
        rcl_publisher_options_t opts = rcl_publisher_get_default_options();
        opts.qos = rmw_qos_profile_default;
        opts.qos.depth = depth;
        rcl_ret_t rc = rcl_publisher_init(&pub, &node_, ts, topic, &opts);
        if (rc != RCL_RET_OK) {
            throw std::runtime_error(std::string("rcl_publisher_init failed on ") + topic + ": " +
                                     rcl_get_error_string().str);
        }
        return pub;
    }

    void DestroyPublisher(rcl_publisher_t* pub) {
        if (pub && rcl_publisher_is_valid(pub)) {
            rcl_ret_t rc = rcl_publisher_fini(pub, &node_);
            (void)rc;
        }
    }

    template <typename MsgT, bool (*InitFn)(MsgT*), void (*FiniFn)(MsgT*), typename Callback>
    std::shared_ptr<SubEntry> CreateSubscription(const rosidl_message_type_support_t* ts,
                                                 const char* topic, size_t depth, Callback cb) {
        auto entry = std::make_shared<SubEntry>();
        rcl_subscription_options_t opts = rcl_subscription_get_default_options();
        opts.qos = rmw_qos_profile_default;
        opts.qos.depth = depth;
        rcl_ret_t rc = rcl_subscription_init(&entry->sub, &node_, ts, topic, &opts);
        if (rc != RCL_RET_OK) {
            throw std::runtime_error(std::string("rcl_subscription_init failed on ") + topic + ": " +
                                     rcl_get_error_string().str);
        }
        entry->active = true;
        entry->drain_fn = [cb = std::move(cb)](rcl_subscription_t* s) {
            MsgT msg;
            if (!InitFn(&msg)) return;
            rmw_message_info_t info = rmw_get_zero_initialized_message_info();
            while (rcl_take(s, &msg, &info, nullptr) == RCL_RET_OK) {
                cb(&msg);
            }
            FiniFn(&msg);
        };
        std::lock_guard<std::mutex> lk(mu_);
        subs_.push_back(entry);
        return entry;
    }

    void RemoveSubscription(std::shared_ptr<SubEntry>& entry) {
        if (!entry) return;
        std::lock_guard<std::mutex> lk(mu_);
        if (entry->active && valid_) {
            rcl_ret_t rc = rcl_subscription_fini(&entry->sub, &node_);
            (void)rc;
            entry->active = false;
        }
        entry.reset();
    }

    void SpinOnce(int64_t timeout_ns) {
        std::vector<std::shared_ptr<SubEntry>> snapshot;
        {
            std::lock_guard<std::mutex> lk(mu_);
            snapshot.reserve(subs_.size());
            for (auto& s : subs_) {
                if (s && s->active) snapshot.push_back(s);
            }
        }
        if (snapshot.empty()) return;

        auto& rt = Runtime::Instance();
        if (!rcl_context_is_valid(&rt.context)) return;

        rcl_allocator_t alloc = rcl_get_default_allocator();
        rcl_wait_set_t ws = rcl_get_zero_initialized_wait_set();
        if (rcl_wait_set_init(&ws, snapshot.size(), 0, 0, 0, 0, 0, &rt.context, alloc) != RCL_RET_OK) {
            rcl_reset_error();
            return;
        }
        (void)rcl_wait_set_clear(&ws);
        for (auto& s : snapshot) {
            (void)rcl_wait_set_add_subscription(&ws, &s->sub, nullptr);
        }
        rcl_ret_t rc = rcl_wait(&ws, timeout_ns);
        if (rc == RCL_RET_OK) {
            for (size_t i = 0; i < snapshot.size(); ++i) {
                if (ws.subscriptions[i] != nullptr && snapshot[i]->active) {
                    snapshot[i]->drain_fn(&snapshot[i]->sub);
                }
            }
        } else if (rc != RCL_RET_TIMEOUT) {
            rcl_reset_error();
        }
        (void)rcl_wait_set_fini(&ws);
    }

private:
    rcl_node_t node_ = rcl_get_zero_initialized_node();
    bool valid_ = false;
    std::mutex mu_;
    std::vector<std::shared_ptr<SubEntry>> subs_;
};

inline void spin_some(const Node::SharedPtr& node) {
    if (node) node->SpinOnce(0);
}

inline void spin(const Node::SharedPtr& node) {
    constexpr int64_t kWaitNs = 2 * 1000 * 1000;  // 2 ms
    while (ok() && node) {
        node->SpinOnce(kWaitNs);
    }
}

template <typename StampT>
inline double stamp_to_seconds(const StampT& stamp) {
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

}  // namespace rcl_lite
