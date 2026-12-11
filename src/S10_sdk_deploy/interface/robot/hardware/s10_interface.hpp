#pragma once

#include "robot_interface.h"
#include "dds_interface.hpp"

class S10Interface : public DdsInterface {
protected:
    void ResetPositionOffset();

public:
    S10Interface(const std::string &robot_name);
    ~S10Interface() override;

    virtual void Start() override;
    virtual void Stop() override;

    /**
     * Sends joint commands to the robot.
     * Input matrix layout: [dof × 5] → [kp, pos, kd, vel, torque_ff]
     * 
     * ⚠ Torque values (column 4) are protected by low-level hardware torque limits
     *    → commands exceeding limits are saturated at the firmware/hardware level
     * 
     * Joints with index % 4 == 3 have kp forced to 0 (velocity/torque mode)
     */
    virtual void SetJointCommand(JointCmdMat input) override;
};
