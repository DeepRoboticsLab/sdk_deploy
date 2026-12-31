#pragma once

#include "ros_node.h"
#include <functional>
#include <rmw/qos_profiles.h>
#include <drdds/msg/joints_data_cmd.hpp>

namespace s10 {
using PublishJoints = std::function<void(const drdds::msg::JointsDataCmd&)>;
PublishJoints MakeJointPublisher(const NodePtr& node);

template<class Message>
SubscriptionPtr Subscribe(const NodePtr& node, const char* topic,
                          std::function<void(const Message&)> callback,
                          rmw_qos_profile_t qos = rmw_qos_profile_default);
}
