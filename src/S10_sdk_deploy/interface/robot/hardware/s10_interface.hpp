#pragma once

#include "robot_interface.h"
#include "dds_interface.hpp"

class S10Interface : public DdsInterface {
protected:
    void ResetPositionOffset();

public:
    explicit S10Interface(const std::string &robot_name);
    ~S10Interface() override;

    virtual void Start() override;
    virtual void Stop() override;
    virtual void SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) override;
};
