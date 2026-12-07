#include "common_types.h"
#include "custom_types.h"
using namespace types;
#include "s10_io_factory.hpp"
#include "dds_command_interface.hpp"

namespace interface {
std::shared_ptr<UserCommandInterface> CreateDdsCommandInterface(types::RobotName robot_name,
                                                                const rcl_lite::Node::SharedPtr& node) {
    auto p = std::make_shared<::DdsCommandInterface>(robot_name);
    if (node) p->SetNode(node);
    return p;
}
}  // namespace interface
