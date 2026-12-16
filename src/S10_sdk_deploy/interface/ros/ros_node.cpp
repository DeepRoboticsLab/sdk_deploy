#include "ros_node.hpp"
#include "posix_sync.hpp"

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <strings.h>
#include <stdexcept>
#include <vector>

#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rcutils/allocator.h>
#include <rmw/qos_profiles.h>

namespace s10_ros {

namespace {

volatile sig_atomic_t g_signal_shutdown = 0;

bool IsForceReliableQos() {
    const char* env = std::getenv("S10_DDS_QOS");
    return (env != nullptr && ::strcasecmp(env, "reliable") == 0);
}

void SignalHandler(int sig) {
    if (g_signal_shutdown) {
        std::signal(sig, SIG_DFL);
        std::raise(sig);
        return;
    }
    g_signal_shutdown = 1;
}

struct ContextHolder {
    rcl_context_t context;
    s10_sync::PosixMutex mutex;
    std::vector<Node*> active_nodes;
    bool initialized = false;
    bool shutdown_done = false;

    ContextHolder() : context(rcl_get_zero_initialized_context()) {}

    ~ContextHolder() {
        Shutdown();
        if (initialized) {
            if (rcl_context_fini(&context) != RCL_RET_OK) {
                rcl_reset_error();
            }
            initialized = false;
        }
    }

    void Shutdown() {
        s10_sync::PosixLockGuard lock(mutex);
        if (initialized && !shutdown_done) {
            if (rcl_context_is_valid(&context)) {
                if (rcl_shutdown(&context) != RCL_RET_OK) {
                    rcl_reset_error();
                }
            }
            shutdown_done = true;
        }
        // Wake all live nodes while holding mutex (Wake() takes no locks -> deadlock-free,
        // prevents concurrent Node::~Impl() destruction UAF).
        for (Node* n : active_nodes) {
            if (n) n->Wake();
        }
    }
};

s10_sync::PosixMutex g_ctx_mutex;
std::shared_ptr<ContextHolder> g_ctx;

std::shared_ptr<ContextHolder> GetContext() {
    s10_sync::PosixLockGuard lock(g_ctx_mutex);
    return g_ctx;
}

}  // namespace

void init(int argc, const char* const* argv) {
    s10_sync::PosixLockGuard lock(g_ctx_mutex);
    if (g_ctx && g_ctx->initialized && !g_ctx->shutdown_done) {
        return;
    }

    g_signal_shutdown = 0;
    auto holder = std::make_shared<ContextHolder>();
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    rcl_ret_t rc = rcl_init_options_init(&init_options, allocator);
    if (rc != RCL_RET_OK) {
        std::string err = rcl_get_error_string().str;
        rcl_reset_error();
        throw std::runtime_error("rcl_init_options_init failed: " + err);
    }

    rc = rcl_init(argc, argv, &init_options, &holder->context);
    if (rcl_init_options_fini(&init_options) != RCL_RET_OK) {
        rcl_reset_error();
    }
    if (rc != RCL_RET_OK) {
        std::string err = rcl_get_error_string().str;
        rcl_reset_error();
        throw std::runtime_error("rcl_init failed: " + err);
    }

    holder->initialized = true;
    g_ctx = std::move(holder);

    struct sigaction sa {};
    sa.sa_handler = SignalHandler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
}

bool ok() {
    if (g_signal_shutdown) {
        return false;
    }
    auto ctx = GetContext();
    if (!ctx || !ctx->initialized || ctx->shutdown_done) {
        return false;
    }
    return rcl_context_is_valid(&ctx->context);
}

void shutdown() {
    g_signal_shutdown = 1;
    std::shared_ptr<ContextHolder> ctx;
    {
        s10_sync::PosixLockGuard lock(g_ctx_mutex);
        ctx = std::move(g_ctx);
    }
    if (ctx) {
        ctx->Shutdown();
    }
}

struct SubEntry {
    uint64_t id = 0;
    rcl_node_t* node = nullptr;
    rcl_subscription_t sub;
    std::atomic<bool> removed{false};
    SubscriptionCallback on_ready = nullptr;
    void* user_data = nullptr;

    SubEntry() : sub(rcl_get_zero_initialized_subscription()) {}
    ~SubEntry() {
        if (node) {
            if (rcl_subscription_fini(&sub, node) != RCL_RET_OK) {
                rcl_reset_error();
            }
        }
    }
};

struct Node::Impl {
    std::shared_ptr<ContextHolder> ctx;
    Node* owner = nullptr;
    rcl_node_t node;
    rcl_guard_condition_t wake_guard;
    rcl_wait_set_t wait_set;
    size_t wait_set_sub_cap = 0;
    bool node_initialized = false;
    bool wake_guard_initialized = false;
    bool wait_set_initialized = false;

    s10_sync::PosixMutex pub_mutex;
    std::vector<std::unique_ptr<rcl_publisher_t>> publishers;

    s10_sync::PosixMutex sub_mutex;
    uint64_t next_sub_id = 1;
    std::vector<std::shared_ptr<SubEntry>> subscriptions;

    Impl()
        : node(rcl_get_zero_initialized_node()),
          wake_guard(rcl_get_zero_initialized_guard_condition()),
          wait_set(rcl_get_zero_initialized_wait_set()) {}

    ~Impl() {
        if (ctx) {
            s10_sync::PosixLockGuard lock(ctx->mutex);
            auto& vec = ctx->active_nodes;
            for (auto it = vec.begin(); it != vec.end();) {
                if (*it == owner) {
                    it = vec.erase(it);
                } else {
                    ++it;
                }
            }
        }
        if (wait_set_initialized) {
            if (rcl_wait_set_fini(&wait_set) != RCL_RET_OK) {
                rcl_reset_error();
            }
            wait_set_initialized = false;
        }
        {
            s10_sync::PosixLockGuard lock(sub_mutex);
            subscriptions.clear();
        }
        {
            s10_sync::PosixLockGuard lock(pub_mutex);
            for (auto& pub : publishers) {
                if (rcl_publisher_fini(pub.get(), &node) != RCL_RET_OK) {
                    rcl_reset_error();
                }
            }
            publishers.clear();
        }
        if (wake_guard_initialized) {
            if (rcl_guard_condition_fini(&wake_guard) != RCL_RET_OK) {
                rcl_reset_error();
            }
            wake_guard_initialized = false;
        }
        if (node_initialized) {
            if (rcl_node_fini(&node) != RCL_RET_OK) {
                rcl_reset_error();
            }
            node_initialized = false;
        }
    }
};

Node::Node(const std::string& name, const std::string& ns)
    : impl_(std::make_unique<Impl>()) {
    impl_->owner = this;
    impl_->ctx = GetContext();
    if (!impl_->ctx || !impl_->ctx->initialized) {
        throw std::runtime_error("s10_ros::Node created before s10_ros::init()");
    }

    rcl_node_options_t node_opts = rcl_node_get_default_options();
    rcl_ret_t rc = rcl_node_init(
        &impl_->node, name.c_str(), ns.c_str(), &impl_->ctx->context, &node_opts);
    if (rc != RCL_RET_OK) {
        std::string err = rcl_get_error_string().str;
        rcl_reset_error();
        throw std::runtime_error("rcl_node_init failed: " + err);
    }
    impl_->node_initialized = true;

    rcl_guard_condition_options_t gc_opts = rcl_guard_condition_get_default_options();
    rc = rcl_guard_condition_init(&impl_->wake_guard, &impl_->ctx->context, gc_opts);
    if (rc != RCL_RET_OK) {
        std::string err = rcl_get_error_string().str;
        rcl_reset_error();
        throw std::runtime_error("rcl_guard_condition_init failed: " + err);
    }
    impl_->wake_guard_initialized = true;

    {
        s10_sync::PosixLockGuard lock(impl_->ctx->mutex);
        impl_->ctx->active_nodes.push_back(this);
    }
}

Node::~Node() = default;

PublisherHandle Node::CreatePublisher(
    const std::string& topic,
    const rosidl_message_type_support_t* type_support,
    size_t qos_depth) {
    auto pub = std::make_unique<rcl_publisher_t>(rcl_get_zero_initialized_publisher());
    rcl_publisher_options_t pub_opts = rcl_publisher_get_default_options();
    pub_opts.qos = rmw_qos_profile_default;
    pub_opts.qos.depth = qos_depth;

    rcl_ret_t rc = rcl_publisher_init(
        pub.get(), &impl_->node, type_support, topic.c_str(), &pub_opts);
    if (rc != RCL_RET_OK) {
        std::string err = rcl_get_error_string().str;
        rcl_reset_error();
        throw std::runtime_error("rcl_publisher_init(" + topic + ") failed: " + err);
    }

    s10_sync::PosixLockGuard lock(impl_->pub_mutex);
    PublisherHandle handle = pub.get();
    impl_->publishers.push_back(std::move(pub));
    return handle;
}

bool Node::Publish(PublisherHandle pub, const void* ros_message) {
    if (!pub || !ros_message) {
        return false;
    }
    s10_sync::PosixLockGuard lock(impl_->pub_mutex);
    rcl_ret_t rc = rcl_publish(pub, ros_message, nullptr);
    if (rc != RCL_RET_OK) {
        rcl_reset_error();
        return false;
    }
    return true;
}

uint64_t Node::AddSubscription(
    const std::string& topic,
    const rosidl_message_type_support_t* type_support,
    size_t qos_depth,
    SubscriptionCallback on_ready,
    void* user_data,
    bool best_effort) {
    auto entry = std::make_shared<SubEntry>();
    entry->node = &impl_->node;
    entry->on_ready = on_ready;
    entry->user_data = user_data;

    rcl_subscription_options_t sub_opts = rcl_subscription_get_default_options();
    sub_opts.qos = rmw_qos_profile_default;
    sub_opts.qos.depth = qos_depth;
    if (best_effort && !IsForceReliableQos()) {
        sub_opts.qos.reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
    }

    rcl_ret_t rc = rcl_subscription_init(
        &entry->sub, &impl_->node, type_support, topic.c_str(), &sub_opts);
    if (rc != RCL_RET_OK) {
        entry->node = nullptr;
        std::string err = rcl_get_error_string().str;
        rcl_reset_error();
        throw std::runtime_error("rcl_subscription_init(" + topic + ") failed: " + err);
    }

    uint64_t assigned_id = 0;
    {
        s10_sync::PosixLockGuard lock(impl_->sub_mutex);
        assigned_id = impl_->next_sub_id++;
        entry->id = assigned_id;
        impl_->subscriptions.push_back(std::move(entry));
    }
    Wake();
    return assigned_id;
}

void Node::RemoveSubscription(uint64_t sub_id) {
    if (sub_id == 0) {
        return;
    }
    std::shared_ptr<SubEntry> removed;
    {
        s10_sync::PosixLockGuard lock(impl_->sub_mutex);
        for (auto it = impl_->subscriptions.begin(); it != impl_->subscriptions.end(); ++it) {
            if ((*it)->id == sub_id) {
                removed = std::move(*it);
                impl_->subscriptions.erase(it);
                break;
            }
        }
    }
    if (removed) {
        removed->removed.store(true);
        Wake();
    }
}

void Node::Wake() {
    if (impl_->wake_guard_initialized) {
        if (rcl_trigger_guard_condition(&impl_->wake_guard) != RCL_RET_OK) {
            rcl_reset_error();
        }
    }
}

void Node::SpinOnce(int64_t timeout_ns) {
    if (!impl_->ctx || !rcl_context_is_valid(&impl_->ctx->context)) {
        return;
    }

    std::vector<std::shared_ptr<SubEntry>> snapshot;
    {
        s10_sync::PosixLockGuard lock(impl_->sub_mutex);
        snapshot = impl_->subscriptions;
    }

    const size_t needed_subs = snapshot.size();
    if (!impl_->wait_set_initialized || impl_->wait_set_sub_cap < needed_subs) {
        if (impl_->wait_set_initialized) {
            if (rcl_wait_set_fini(&impl_->wait_set) != RCL_RET_OK) {
                rcl_reset_error();
            }
            impl_->wait_set_initialized = false;
        }
        const size_t cap = (needed_subs > 8) ? needed_subs : 8;
        rcl_allocator_t allocator = rcl_get_default_allocator();
        rcl_ret_t rc = rcl_wait_set_init(
            &impl_->wait_set, cap, 1, 0, 0, 0, 0, &impl_->ctx->context, allocator);
        if (rc != RCL_RET_OK) {
            rcl_reset_error();
            return;
        }
        impl_->wait_set_sub_cap = cap;
        impl_->wait_set_initialized = true;
    }

    if (rcl_wait_set_clear(&impl_->wait_set) != RCL_RET_OK) {
        rcl_reset_error();
        return;
    }

    for (const auto& entry : snapshot) {
        if (rcl_wait_set_add_subscription(&impl_->wait_set, &entry->sub, nullptr) != RCL_RET_OK) {
            rcl_reset_error();
            return;
        }
    }
    if (rcl_wait_set_add_guard_condition(&impl_->wait_set, &impl_->wake_guard, nullptr) != RCL_RET_OK) {
        rcl_reset_error();
        return;
    }

    rcl_ret_t rc = rcl_wait(&impl_->wait_set, timeout_ns);
    if (rc == RCL_RET_TIMEOUT) {
        return;
    }
    if (rc != RCL_RET_OK) {
        rcl_reset_error();
        return;
    }

    const size_t count = (snapshot.size() < impl_->wait_set.size_of_subscriptions)
                             ? snapshot.size()
                             : impl_->wait_set.size_of_subscriptions;
    for (size_t i = 0; i < count; ++i) {
        if (impl_->wait_set.subscriptions[i] != nullptr &&
            !snapshot[i]->removed.load() &&
            snapshot[i]->on_ready != nullptr) {
            snapshot[i]->on_ready(snapshot[i]->user_data, &snapshot[i]->sub);
        }
    }
}

void spin_some(const std::shared_ptr<Node>& node) {
    if (node) {
        node->SpinOnce(0);
    }
}

void spin(const std::shared_ptr<Node>& node) {
    if (!node) {
        return;
    }
    constexpr int64_t kSpinSliceNs = 20LL * 1000LL * 1000LL;
    while (ok()) {
        node->SpinOnce(kSpinSliceNs);
    }
}

}  // namespace s10_ros
