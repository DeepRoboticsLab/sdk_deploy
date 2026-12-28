#ifdef S10_LEGACY_RCLCPP
#include "remote.hpp"
#include <rclcpp/node.hpp>
#else
#include "endpoint.hpp"
#endif
#include "drdds/msg/steer.hpp"
#include "std_msgs/msg/string.hpp"

#include <rosidl_typesupport_cpp/message_type_support.hpp>

namespace s10::ros {
template<typename Message>
RemoteListener ListenForCommand(const Node& node, const char* topic,
    std::function<void(std::shared_ptr<Message>)> callback) {
#ifdef S10_LEGACY_RCLCPP
    return node->create_subscription<Message>(topic, 10, std::move(callback));
#else
    const detail::Binding binding{
        rosidl_typesupport_cpp::get_message_type_support_handle<Message>(),
        []() -> detail::AnyMessage { return std::make_shared<Message>(); },
        [](const void* view) -> detail::AnyMessage {
            return std::make_shared<Message>(*static_cast<const Message*>(view));
        }};
    return detail::MakeRemoteListener(node, topic, binding,
        [callback = std::move(callback)](detail::AnyMessage msg) {
            callback(std::static_pointer_cast<Message>(std::move(msg)));
        });
#endif
}

using Axes = drdds::msg::Steer;
using Key = std_msgs::msg::String;
template RemoteListener ListenForCommand<Axes>(
    const Node&, const char*, std::function<void(std::shared_ptr<Axes>)>);
template RemoteListener ListenForCommand<Key>(
    const Node&, const char*, std::function<void(std::shared_ptr<Key>)>);
}  // namespace s10::ros
