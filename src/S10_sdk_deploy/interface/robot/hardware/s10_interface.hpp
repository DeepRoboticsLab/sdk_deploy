#pragma once

#include "robot_interface.h"
#include "dds_interface.hpp"

class S10Interface : public DdsInterface {
protected:
    void ResetPositionOffset() override;

public:
    S10Interface(const std::string &robot_name);
    ~S10Interface() override;

    void Start() override;
    void Stop() override;
    void SetJointCommand(MatXf input) override;
};
