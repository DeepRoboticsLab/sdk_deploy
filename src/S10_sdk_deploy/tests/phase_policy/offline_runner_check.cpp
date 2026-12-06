// Native SDK runner test: synthetic state only, no ROS, DDS or robot connection.
#include <chrono>
#include <unordered_map>
#define S10PolicyRunner OriginalS10PolicyRunner
#include "original/s10_policy_runner.hpp"
#undef S10PolicyRunner
#include "s10_policy_runner.hpp"

int main(int argc,char**argv){
    if(argc!=4)return 2;
    OriginalS10PolicyRunner original("original",argv[1]);
    S10PolicyRunner compatible("compatible",argv[1]);
    S10PolicyRunner phase("phase",argv[2]);
    original.OnEnter();compatible.OnEnter();phase.OnEnter();
    if(compatible.GetObservationDimension()!=57 || (phase.GetObservationDimension()!=589 && phase.GetObservationDimension()!=76))return 3;
    RobotBasicState state;
    state.joint_pos<<.05,-.35,.65,0.,-.05,-.35,.65,0.,.05,.35,-.65,0.,-.05,.35,-.65,0.;
    UserCommand command;
    float maximum=0.f;
    std::ofstream trace(argv[3]);
    trace<<std::setprecision(9);
    auto start=std::chrono::steady_clock::now();
    for(int step=0;step<600;++step){
        double t=step*.02;
        float angle=.02*std::sin(t*.3);
        float roll=(step>=220 && step<280)||(step>=420 && step<480)?.15f:((step>=280 && step<310)?.36f:0.f);
        state.base_rot_mat=(Eigen::AngleAxisf(angle,Vec3f::UnitZ())*Eigen::AngleAxisf(roll,Vec3f::UnitX())).toRotationMatrix();
        state.base_omega<<0.,0.,.006*std::cos(t*.3);
        for(int i=0;i<16;++i){state.joint_vel(i)=.01*std::sin(t+i);state.joint_tau(i)=i*.2f;}
        command.forward_vel_scale=(step>=520)?(.05f/1.5f):0.f;
        // Direct lateral-to-yaw switching exercises independent phase clocks.
        command.turnning_vel_scale=(step>=400 && step<500)?(.05f/.6f):0.f;
        command.side_vel_scale=(step>=200 && step<400)?.1f:0.f;
        auto a=original.getRobotAction(state,command).ConvertToMat();
        auto b=compatible.getRobotAction(state,command).ConvertToMat();
        maximum=std::max(maximum,(a-b).cwiseAbs().maxCoeff());
        auto c=phase.getRobotAction(state,command).ConvertToMat();
        if(!c.allFinite())return 4;
        trace<<step;
        const auto& observation=phase.GetLastObservation();
        for(int i=0;i<phase.GetObservationDimension();++i)trace<<","<<observation(i);
        for(int i=0;i<16;++i)trace<<","<<c(i,1)<<","<<c(i,3);
        trace<<"\n";
    }
    double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    if(maximum!=0.f)return 5;
    std::cout<<"{\"old_sdk_max_abs_difference\":"<<maximum<<",\"samples\":600,\"total_seconds\":"
             <<elapsed<<",\"runtime\":\""<<OrtGetApiBase()->GetVersionString()<<"\"}"<<std::endl;
}
