#include "quadruped_wheel/qw_state_machine.hpp"
#include "ros_node.hpp"
#include <cstdio>

#ifdef USE_SIMULATION
    #define BACKWARD_HAS_DW 1
    #include "backward.hpp"
    namespace backward{
        backward::SignalHandling sh;
    }
#endif

using namespace types;
MotionStateFeedback StateBase::msfb_ = MotionStateFeedback();

int main(){
    std::printf("State Machine Start Running\n");
    std::fflush(stdout);
    s10_ros::init(0, nullptr);
    //KeyBoard control
    std::shared_ptr<StateMachineBase> fsm = std::make_shared<qw::QwStateMachine>(RobotName::S10, RemoteCommandType::kKeyBoard);
    //Gamepad control (UDP)
    // std::shared_ptr<StateMachineBase> fsm = std::make_shared<qw::QwStateMachine>(RobotName::S10, RemoteCommandType::kGamepad);
    //DDS control (ROS 2 topic)
    // std::shared_ptr<StateMachineBase> fsm = std::make_shared<qw::QwStateMachine>(RobotName::S10, RemoteCommandType::kDDS);
    
    fsm->Start();
    if (s10_ros::ok()) {
        fsm->Run();
    }
    fsm->Stop();
    fsm.reset();

    s10_ros::shutdown();
    return 0;
}
