#pragma once

#include <chrono>
#include <cstddef>
#include <memory>

// The ROS C types are deliberately confined to rcl_node_wrapper.cpp.
struct rosidl_message_type_support_t;

class RclNode {
public:
    enum class Qos { Default, SensorData };

    class Publisher {
    public:
        Publisher() noexcept = default;
        ~Publisher() noexcept;
        Publisher(Publisher&& other) noexcept;
        Publisher& operator=(Publisher&& other) noexcept;
        Publisher(const Publisher&) = delete;
        Publisher& operator=(const Publisher&) = delete;

    private:
        friend class RclNode;
        friend struct State;
        struct Impl;
        std::shared_ptr<Impl> impl_;
    };

    class Subscription {
    public:
        Subscription() noexcept = default;
        ~Subscription() noexcept;
        Subscription(Subscription&& other) noexcept;
        Subscription& operator=(Subscription&& other) noexcept;
        Subscription(const Subscription&) = delete;
        Subscription& operator=(const Subscription&) = delete;

    private:
        friend class RclNode;
        friend struct State;
        struct Impl;
        std::shared_ptr<Impl> impl_;
    };

    // Idempotent. Init must precede GetInstance(); reinitialization after
    // Shutdown() is supported.
    static void Init(int argc = 0, char** argv = nullptr);
    static void Shutdown();
    static bool Ok();
    static std::shared_ptr<RclNode> GetInstance();

    RclNode();
    ~RclNode();
    RclNode(const RclNode&) = delete;
    RclNode& operator=(const RclNode&) = delete;

    Publisher CreatePublisher(
        const char* topic,
        const rosidl_message_type_support_t* type_support,
        Qos qos = Qos::Default,
        std::size_t depth = 10);

    // message_storage must remain valid for the callback only. It is released
    // with message_fini after every successful take.
    Subscription CreateSubscription(
        const char* topic,
        const rosidl_message_type_support_t* type_support,
        void (*callback)(const void*, void*),
        void* user_data,
        std::size_t message_size,
        bool (*message_init)(void*),
        void (*message_fini)(void*),
        Qos qos = Qos::Default,
        std::size_t depth = 10);

    void Publish(const Publisher& publisher, const void* message);

    // timeout == 0 is non-blocking. Callbacks run after internal locks release.
    void SpinSome(std::chrono::nanoseconds timeout = std::chrono::nanoseconds(0));
    void Spin();
    bool IsOk() const noexcept;

private:
    struct Impl;
    struct State;
    std::unique_ptr<Impl> impl_;
};

using RclNodeWrapper = RclNode;

void RclInit(int argc = 0, char** argv = nullptr);
void RclShutdown();
bool RclOk();
