#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

struct rosidl_message_type_support_t;
struct rcl_publisher_s;
struct rcl_subscription_s;

namespace s10_ros {

using PublisherHandle = rcl_publisher_s*;
using SubscriptionCallback = void (*)(void*, rcl_subscription_s*);

void init(int argc = 0, const char* const* argv = nullptr);
bool ok();
void shutdown();

class Node {
public:
    explicit Node(const std::string& name, const std::string& ns = "");
    ~Node();

    Node(const Node&) = delete;
    Node& operator=(const Node&) = delete;

    PublisherHandle CreatePublisher(
        const std::string& topic,
        const rosidl_message_type_support_t* type_support,
        size_t qos_depth = 10);

    bool Publish(PublisherHandle pub, const void* ros_message);

    uint64_t AddSubscription(
        const std::string& topic,
        const rosidl_message_type_support_t* type_support,
        size_t qos_depth,
        SubscriptionCallback on_ready,
        void* user_data,
        bool best_effort = false);

    void RemoveSubscription(uint64_t sub_id);

    void SpinOnce(int64_t timeout_ns);
    void Wake();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

void spin_some(const std::shared_ptr<Node>& node);
void spin(const std::shared_ptr<Node>& node);

}  // namespace s10_ros
