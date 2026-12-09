#include "rcl_node_wrapper.hpp"

#include <algorithm>
#include <atomic>
#include <csignal>
#include <cstring>
#include <limits>
#include <mutex>
#include <new>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rcutils/allocator.h>
#include <rmw/qos_profiles.h>
#include <rosidl_runtime_c/message_type_support_struct.h>

namespace {

std::mutex context_mutex;
bool context_initialized = false;
rcl_context_t context;
rcl_init_options_t init_options;
std::shared_ptr<RclNode> node_instance;
std::atomic<bool> sigint_requested{false};
static_assert(std::atomic<bool>::is_always_lock_free, "atomic<bool> must be lock-free");
bool sigint_handler_installed = false;
struct sigaction previous_sigint_action{};

extern "C" void HandleSigint(int) noexcept {
    sigint_requested.store(true, std::memory_order_relaxed);
}

void Check(rcl_ret_t result, const char* operation) {
    if (result == RCL_RET_OK) return;
    std::string message = std::string(operation) + ": ";
    if (rcl_error_is_set()) {
        message += rcl_get_error_string().str;
        rcl_reset_error();
    } else {
        message += "rcl error " + std::to_string(static_cast<int>(result));
    }
    throw std::runtime_error(message);
}

struct MessageHolder {
    void* data;
    void (*fini)(void*);

    MessageHolder(void* value, void (*destroy)(void*)) : data(value), fini(destroy) {}
    ~MessageHolder() {
        if (data) {
            if (fini) fini(data);
            ::operator delete(data);
        }
    }
    MessageHolder(const MessageHolder&) = delete;
    MessageHolder& operator=(const MessageHolder&) = delete;
};

}  // namespace

struct RclNode::Subscription::Impl {
    std::weak_ptr<RclNode::State> state;
    std::atomic<bool> active{true};
    std::mutex cb_mutex;
    rcl_subscription_t subscription = rcl_get_zero_initialized_subscription();
    void (*callback)(const void*, void*) = nullptr;
    void* user_data = nullptr;
    std::size_t message_size;
    bool (*message_init)(void*);
    void (*message_fini)(void*);
};

struct RclNode::State {
    rcl_node_t node = rcl_get_zero_initialized_node();
    std::mutex mutex;
    std::mutex pub_mutex;
    std::vector<std::shared_ptr<RclNode::Subscription::Impl>> subscriptions;

    explicit State(const char* name) {
        rcl_node_options_t node_options = rcl_node_get_default_options();
        Check(rcl_node_init(&node, name, "", &context, &node_options), "rcl_node_init");
    }
    ~State() {
        for (const auto& subscription : subscriptions) {
            const auto result = rcl_subscription_fini(&subscription->subscription, &node);
            if (result != RCL_RET_OK && rcl_error_is_set()) rcl_reset_error();
        }
        subscriptions.clear();
        rcl_ret_t result = rcl_node_fini(&node);
        if (result != RCL_RET_OK && rcl_error_is_set()) rcl_reset_error();
    }

    void Remove(const rcl_subscription_t* subscription) {
        std::shared_ptr<Subscription::Impl> sub;
        {
            std::lock_guard<std::mutex> lock(mutex);
            for (auto it = subscriptions.begin(); it != subscriptions.end(); ++it) {
                if (&(*it)->subscription == subscription) {
                    sub = std::move(*it);
                    sub->active.store(false, std::memory_order_release);
                    subscriptions.erase(it);
                    break;
                }
            }
        }
        if (!sub) return;
        std::lock_guard<std::mutex> cb_lock(sub->cb_mutex);
        std::lock_guard<std::mutex> lock(mutex);
        rcl_ret_t result = rcl_subscription_fini(&sub->subscription, &node);
        if (result != RCL_RET_OK && rcl_error_is_set()) rcl_reset_error();
    }
};

struct RclNode::Impl {
    std::shared_ptr<State> state;
};

struct RclNode::Publisher::Impl {
    std::shared_ptr<RclNode::State> state;
    rcl_publisher_t publisher = rcl_get_zero_initialized_publisher();

    ~Impl() {
        if (!state) return;
        std::lock_guard<std::mutex> lock(state->pub_mutex);
        rcl_ret_t result = rcl_publisher_fini(&publisher, &state->node);
        if (result != RCL_RET_OK && rcl_error_is_set()) rcl_reset_error();
    }
};

RclNode::Publisher::~Publisher() = default;

RclNode::Publisher::Publisher(Publisher&& other) noexcept = default;

RclNode::Publisher& RclNode::Publisher::operator=(Publisher&& other) noexcept = default;

RclNode::Subscription::~Subscription() {
    if (!impl_) return;
    auto state = impl_->state.lock();
    if (state) state->Remove(&impl_->subscription);
}

RclNode::Subscription::Subscription(Subscription&& other) noexcept = default;

RclNode::Subscription& RclNode::Subscription::operator=(Subscription&& other) noexcept {
    if (this == &other) return *this;
    if (impl_) {
        auto state = impl_->state.lock();
        if (state) state->Remove(&impl_->subscription);
    }
    impl_ = std::move(other.impl_);
    return *this;
}

RclNode::RclNode() : impl_(std::make_unique<Impl>()) {
    impl_->state = std::make_shared<State>("s10_sdk_deploy");
}

RclNode::~RclNode() = default;

void RclNode::Init(int argc, char** argv) {
    std::lock_guard<std::mutex> lock(context_mutex);
    if (context_initialized) return;
    context = rcl_get_zero_initialized_context();
    init_options = rcl_get_zero_initialized_init_options();
    Check(rcl_init_options_init(&init_options, rcl_get_default_allocator()), "rcl_init_options_init");
    sigint_requested.store(false, std::memory_order_relaxed);
    const rcl_ret_t result = rcl_init(argc, argv, &init_options, &context);
    if (result != RCL_RET_OK) {
        std::string error = rcl_error_is_set() ? rcl_get_error_string().str : "rcl_init failed";
        rcl_reset_error();
        rcl_init_options_fini(&init_options);
        throw std::runtime_error(error);
    }
    struct sigaction current{};
    if (sigaction(SIGINT, nullptr, &current) == 0 && (current.sa_flags & SA_SIGINFO) == 0 &&
        current.sa_handler == SIG_DFL) {
        struct sigaction act{};
        sigemptyset(&act.sa_mask);
        act.sa_flags = 0;
        act.sa_handler = &HandleSigint;
        if (sigaction(SIGINT, &act, &previous_sigint_action) == 0) {
            sigint_handler_installed = true;
        }
    }
    context_initialized = true;
}

void RclNode::Shutdown() {
    std::lock_guard<std::mutex> lock(context_mutex);
    node_instance.reset();
    if (!context_initialized) return;
    rcl_ret_t result = rcl_shutdown(&context);
    if (result != RCL_RET_OK && rcl_error_is_set()) rcl_reset_error();
    result = rcl_context_fini(&context);
    if (result != RCL_RET_OK && rcl_error_is_set()) rcl_reset_error();
    result = rcl_init_options_fini(&init_options);
    if (result != RCL_RET_OK && rcl_error_is_set()) rcl_reset_error();
    if (sigint_handler_installed) {
        struct sigaction current{};
        if (sigaction(SIGINT, nullptr, &current) == 0 && (current.sa_flags & SA_SIGINFO) == 0 &&
            current.sa_handler == &HandleSigint) {
            sigaction(SIGINT, &previous_sigint_action, nullptr);
        }
        sigint_handler_installed = false;
        previous_sigint_action = {};
    }
    context_initialized = false;
}

bool RclNode::Ok() {
    if (sigint_requested.load(std::memory_order_relaxed)) return false;
    std::lock_guard<std::mutex> lock(context_mutex);
    return context_initialized && rcl_context_is_valid(&context);
}

std::shared_ptr<RclNode> RclNode::GetInstance() {
    std::lock_guard<std::mutex> lock(context_mutex);
    if (!context_initialized || !rcl_context_is_valid(&context)) {
        throw std::logic_error("RclInit() must succeed before RclNode::GetInstance()");
    }
    if (!node_instance) node_instance = std::shared_ptr<RclNode>(new RclNode);
    return node_instance;
}

RclNode::Publisher RclNode::CreatePublisher(
    const char* topic,
    const rosidl_message_type_support_t* type_support,
    Qos qos,
    std::size_t depth) {
    if (!topic || !type_support) throw std::invalid_argument("publisher topic/type is null");
    auto impl = std::make_shared<Publisher::Impl>();
    rcl_publisher_options_t options = rcl_publisher_get_default_options();
    options.qos = qos == Qos::SensorData ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
    if (depth > 0) options.qos.depth = depth;
    {
        std::lock_guard<std::mutex> lock(impl_->state->pub_mutex);
        Check(rcl_publisher_init(&impl->publisher, &impl_->state->node, type_support, topic, &options),
              "rcl_publisher_init");
    }
    impl->state = impl_->state;
    Publisher publisher;
    publisher.impl_ = std::move(impl);
    return publisher;
}

RclNode::Subscription RclNode::CreateSubscription(
    const char* topic,
    const rosidl_message_type_support_t* type_support,
    void (*callback)(const void*, void*),
    void* user_data,
    std::size_t message_size,
    bool (*message_init)(void*),
    void (*message_fini)(void*),
    Qos qos,
    std::size_t depth) {
    if (!topic || !type_support || callback == nullptr || message_size == 0) {
        throw std::invalid_argument("invalid subscription arguments");
    }
    auto impl = std::make_shared<Subscription::Impl>();
    impl->state = impl_->state;
    impl->callback = callback;
    impl->user_data = user_data;
    impl->message_size = message_size;
    impl->message_init = message_init;
    impl->message_fini = message_fini;
    rcl_subscription_options_t options = rcl_subscription_get_default_options();
    options.qos = qos == Qos::SensorData ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
    if (depth > 0) options.qos.depth = depth;
    Check(rcl_subscription_init(&impl->subscription, &impl_->state->node, type_support, topic, &options),
          "rcl_subscription_init");
    std::lock_guard<std::mutex> lock(impl_->state->mutex);
    impl_->state->subscriptions.push_back(impl);
    Subscription subscription;
    subscription.impl_ = std::move(impl);
    return subscription;
}

void RclNode::Publish(const Publisher& publisher, const void* message) {
    if (!publisher.impl_ || !message) throw std::invalid_argument("invalid publisher/message");
    std::lock_guard<std::mutex> lock(publisher.impl_->state->pub_mutex);
    Check(rcl_publish(&publisher.impl_->publisher, message, nullptr), "rcl_publish");
}

void RclNode::SpinSome(std::chrono::nanoseconds timeout) {
    if (sigint_requested.load(std::memory_order_relaxed)) return;
    auto state = impl_->state;
    std::unique_lock<std::mutex> lock(state->mutex);
    if (state->subscriptions.empty()) return;
    std::vector<std::shared_ptr<Subscription::Impl>> subscriptions = state->subscriptions;

    rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
    Check(rcl_wait_set_init(&wait_set, subscriptions.size(), 0, 0, 0, 0, 0, &context,
                           rcl_get_default_allocator()), "rcl_wait_set_init");
    struct WaitSetGuard {
        rcl_wait_set_t* value;
        ~WaitSetGuard() {
            const auto result = rcl_wait_set_fini(value);
            if (result != RCL_RET_OK && rcl_error_is_set()) rcl_reset_error();
        }
    } guard{&wait_set};

    std::vector<MessageHolder*> messages(subscriptions.size(), nullptr);
    struct MessageGuard {
        std::vector<MessageHolder*>& values;
        ~MessageGuard() { for (auto* value : values) delete value; }
    } message_guard{messages};

    Check(rcl_wait_set_clear(&wait_set), "rcl_wait_set_clear");
    for (const auto& subscription : subscriptions) {
        Check(rcl_wait_set_add_subscription(&wait_set, &subscription->subscription, nullptr),
              "rcl_wait_set_add_subscription");
    }

    const int64_t timeout_ns = timeout.count() < 0 ? 0 :
        static_cast<int64_t>(std::min<int64_t>(timeout.count(),
                                               std::numeric_limits<int64_t>::max()));
    if (sigint_requested.load(std::memory_order_relaxed)) return;
    rcl_ret_t result = rcl_wait(&wait_set, static_cast<rcutils_duration_value_t>(timeout_ns));
    if (sigint_requested.load(std::memory_order_relaxed)) {
        if (result != RCL_RET_OK && rcl_error_is_set()) rcl_reset_error();
        return;
    }
    if (result == RCL_RET_TIMEOUT) return;
    Check(result, "rcl_wait");

    for (std::size_t i = 0; i < subscriptions.size(); ++i) {
        if (wait_set.subscriptions[i] == nullptr) continue;
        void* raw = ::operator new(subscriptions[i]->message_size);
        std::memset(raw, 0, subscriptions[i]->message_size);
        if (subscriptions[i]->message_init && !subscriptions[i]->message_init(raw)) {
            ::operator delete(raw);
            throw std::runtime_error("message_init failed");
        }
        MessageHolder* holder = new MessageHolder(raw, subscriptions[i]->message_fini);
        messages[i] = holder;
        result = rcl_take(&subscriptions[i]->subscription, holder->data, nullptr, nullptr);
        if (result != RCL_RET_OK) {
            delete holder;
            messages[i] = nullptr;
            if (result == RCL_RET_SUBSCRIPTION_TAKE_FAILED) continue;
            Check(result, "rcl_take");
        }
    }

    lock.unlock();
    for (std::size_t i = 0; i < subscriptions.size(); ++i) {
        if (!messages[i]) continue;
        const auto& sub = subscriptions[i];
        std::lock_guard<std::mutex> cb_lock(sub->cb_mutex);
        if (sub->active.load(std::memory_order_acquire)) {
            sub->callback(messages[i]->data, sub->user_data);
        }
    }
}

void RclNode::Spin() {
    while (Ok()) {
        SpinSome(std::chrono::milliseconds(10));
    }
}

bool RclNode::IsOk() const noexcept {
    return RclNode::Ok();
}

void RclInit(int argc, char** argv) { RclNode::Init(argc, argv); }
void RclShutdown() { RclNode::Shutdown(); }
bool RclOk() { return RclNode::Ok(); }
