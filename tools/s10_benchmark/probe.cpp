// Exercise the real S10 policy without instantiating the robot driver.
#include "s10_policy_runner.hpp"
#include <stdexcept>
int main(int argc, char **argv) {
  if (argc != 3) return 2;
  float kp = std::stof(argv[1]), kd = std::stof(argv[2]);
  S10PolicyRunner policy("offline", "src/S10_sdk_deploy/policy/policy.onnx");
  RobotBasicState state(16);
  UserCommand cmd{};
  cmd.forward_vel_scale = 0.25f;
  cmd.side_vel_scale = -0.10f;
  cmd.turnning_vel_scale = 0.15f;
  std::vector<MatXf> reference;
  for (int pass=0; pass<2; ++pass) {
    policy.OnEnter();
    bool wheel_motion = false;
    for (int i=0; i<155; ++i) {
      auto action = policy.getRobotAction(state, cmd);
      MatXf output = action.ConvertToMat();
      if (!output.allFinite() || output.rows()!=16 || output.cols()!=5)
        throw std::runtime_error("invalid output");
      for (int j=0; j<16; ++j) {
        int d=j%4;
        float p = d==3 ? 0.f : d==0 ? kp : 80.f;
        float v = d==3 ? 0.8f : d==0 ? kd : 2.f;
        if (i<150) { p*=0.2f+0.8f*i/150.f; v*=1.5f; }
        if (std::abs(output(j,0)-p)>0.00005f || std::abs(output(j,2)-v)>0.00001f)
          throw std::runtime_error("unexpected gain at frame "+std::to_string(i));
        if (output(j,4)!=0 || (d==3 ? output(j,1)!=0 : output(j,3)!=0))
          throw std::runtime_error("joint/wheel mapping");
        if (d==3 && std::abs(output(j,3))>0.0001f) wheel_motion=true;
      }
      if (pass==0) reference.push_back(output);
      else if (!reference.at(i).isApprox(output,1e-5f)) throw std::runtime_error("re-entry mismatch");
    }
    if (!wheel_motion) throw std::runtime_error("no wheel response");
  }
  std::cout<<"PASS 310 offline ONNX steps, transition, re-entry, wheel mapping, kp="<<kp<<" kd="<<kd<<"\n";
}
