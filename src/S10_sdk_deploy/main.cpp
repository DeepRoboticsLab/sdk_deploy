#include "quadruped_wheel/qw_state_machine.hpp"

#ifdef USE_SIMULATION
    #define BACKWARD_HAS_DW 1
    #include "backward.hpp"
    namespace backward{
        backward::SignalHandling sh;
    }
#endif

using namespace types;
MotionStateFeedback StateBase::msfb_ = MotionStateFeedback();

int main(int argc, char** argv) {
    RemoteCommandType input = RemoteCommandType::kKeyBoard;
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--ros-args") break;
        if (arg == "--gamepad") input = RemoteCommandType::kGamepad;
        else if (arg == "--dds") input = RemoteCommandType::kDDS;
        else if (arg == "--keyboard") input = RemoteCommandType::kKeyBoard;
        else {
            std::cerr << "Usage: rl_deploy [--keyboard|--gamepad|--dds]" << std::endl;
            return 2;
        }
    }
    std::cout << "State Machine Start Running" << std::endl;
    s10::Init();
    qw::QwStateMachine fsm(RobotName::S10, input);
    fsm.Start();
    if (s10::Ok()) fsm.Run();
    fsm.Stop();
    s10::Shutdown();
    return 0;
}
