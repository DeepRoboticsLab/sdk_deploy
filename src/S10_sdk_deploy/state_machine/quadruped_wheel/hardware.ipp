#pragma once
#include "hardware/s10_interface.hpp"

#ifdef S10_CONTROLLER_INPUTS
namespace s10::ros::detail {
template<class Message>
std::shared_ptr<rclcpp::SubscriptionBase> AddSensor(
    const Node&, const char*, const rclcpp::QoS&, Callback<Message>);

struct ControllerInputs {
    std::shared_ptr<rclcpp::SubscriptionBase> joint_data_sub_, imu_data_sub_, health_data_sub_;

    template<class Message>
    static auto Subscribe(const Node& node, const char* topic, const rclcpp::QoS& qos, Callback<Message> fn) {
        return AddSensor<Message>(node, topic, qos, std::move(fn));
    }
};

// Only this final executable-owned type uses the fixed callback set. All
// public DdsInterface and S10Interface constructors keep their native handles.
class ControllerHardware final : public S10Interface {
    ControllerInputs inputs_;
    explicit ControllerHardware(ControllerInputs inputs)
        : S10Interface("S10", inputs), inputs_(std::move(inputs)) {}
public:
    ControllerHardware() : ControllerHardware(ControllerInputs{}) {}
};
}  // namespace s10::ros::detail
#endif

S10_FACTORY std::shared_ptr<RobotInterface> qw::MakeS10() {
#ifdef S10_CONTROLLER_INPUTS
    return std::make_shared<s10::ros::detail::ControllerHardware>();
#else
    return std::make_shared<S10Interface>("S10");
#endif
}
