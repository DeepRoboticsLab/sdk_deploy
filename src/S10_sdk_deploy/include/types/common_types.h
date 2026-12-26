#pragma once

#include "protocol_types.h"
#include "lite_math.hpp"

namespace types {
using Vec3f = lite_math::FixedVec<float, 3>;
using Vec3d = lite_math::FixedVec<double, 3>;
using Vec4f = lite_math::FixedVec<float, 4>;
using Vec4d = lite_math::FixedVec<double, 4>;
using VecXf = lite_math::VecX<float>;
using VecXd = lite_math::VecX<double>;

using Mat3f = lite_math::Mat3<float>;
using Mat3d = lite_math::Mat3<double>;
using MatXf = lite_math::MatX<float>;
using MatXd = lite_math::MatX<double>;

const float gravity = 9.815f;

struct RobotBasicState {
    Vec3f base_rpy;
    Vec4f base_quat;
    Mat3f base_rot_mat;
    Vec3f base_omega;
    Vec3f base_acc;
    MatXf flt_base_acc_mat;
    VecXf joint_pos;
    VecXf joint_vel;
    VecXf joint_tau;

    explicit RobotBasicState(int dof = 16) {
        base_rpy.setZero();
        base_quat.setZero();
        base_rot_mat.setIdentity();
        base_omega.setZero();
        base_acc.setZero();
        flt_base_acc_mat = MatXf::Zero(20, 3);
        joint_pos = VecXf::Zero(dof);
        joint_vel = VecXf::Zero(dof);
        joint_tau = VecXf::Zero(dof);
    }
};

struct RobotAction {
    VecXf goal_joint_pos;
    VecXf goal_joint_vel;
    VecXf kp;
    VecXf kd;
    VecXf tau_ff;

    MatXf ConvertToMat() const {
        MatXf res(goal_joint_pos.rows(), 5);
        res.col(0) = kp;
        res.col(1) = goal_joint_pos;
        res.col(2) = kd;
        res.col(3) = goal_joint_vel;
        res.col(4) = tau_ff;
        return res;
    }
};

}  // namespace types
