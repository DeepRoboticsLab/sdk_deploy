#pragma once

#include "mini_math.hpp"
#include <arpa/inet.h>
#include <climits>
#include <cmath>
#include <csignal>
#include <fcntl.h>
#include <iostream>
#include <limits.h>
#include <map>
#include <memory>
#include <netinet/in.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string>
#include <sys/epoll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/timerfd.h>
#include <sys/types.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace types {
using Vec3f = mini_math::SmallVec<float, 3>;
using Vec3d = mini_math::SmallVec<double, 3>;
using Vec4f = mini_math::SmallVec<float, 4>;
using Vec4d = mini_math::SmallVec<double, 4>;
using VecXf = mini_math::DynVec<float>;
using VecXd = mini_math::DynVec<double>;

using Mat3f = mini_math::Mat3<float>;
using Mat3d = mini_math::Mat3<double>;
using MatXf = mini_math::DynMat<float>;
using MatXd = mini_math::DynMat<double>;

const float gravity = 9.815;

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

    RobotBasicState(int dof = 16) {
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

    MatXf ConvertToMat() {
        MatXf res(goal_joint_pos.rows(), 5);
        res.col(0) = kp;
        res.col(1) = goal_joint_pos;
        res.col(2) = kd;
        res.col(3) = goal_joint_vel;
        res.col(4) = tau_ff;
        return res;
    }
};

struct UserCommand {
    double time_stamp;
    uint8_t safe_control_mode; //0 normal, 1 stand, 2 sit, 3 joint damping
    uint8_t target_mode;
    float forward_vel_scale = 0;
    float side_vel_scale = 0;
    float turnning_vel_scale = 0;
    float reserved_scale;
};

enum FromType {
    inside = 0,
    user,
};

enum class HandleType : uint8_t { xml = 0x00, json = 0x01 };

constexpr int kHeaderSize = 16;
constexpr int kMaxPacketCount = 255;
constexpr uint8_t kMagicByte0 = 0xeb;
constexpr uint8_t kMagicByte2 = 0xeb;
constexpr uint8_t kMagicByte3 = 0x90;
constexpr uint8_t kFromTypeInside = 0x90;
constexpr uint8_t kFromTypeUser = 0x91;
constexpr uint8_t kProtocolVersion = 0x01;

enum HeaderIndex {
    IDX_MAGIC0 = 0,
    IDX_FROM_TYPE_BYTE = 1,
    IDX_MAGIC1 = 2,
    IDX_MAGIC2 = 3,
    IDX_BODYLEN_LO = 4,
    IDX_BODYLEN_HI = 5,
    IDX_DATAID_LO = 6,
    IDX_DATAID_HI = 7,
    IDX_DATATYPE = 8,
    IDX_FRAME_PACKETID = 9,
    IDX_PROTOCOL_VERSION = 10,
    IDX_RESERVED_START = 11,
};

enum TypeHigh : uint32_t {
    BaseTypeHigh = 0x0000,
    CA9TypeHigh  = 0x0010,
    CC3TypeHigh  = 0x0020,
    CR1TypeHigh  = 0x0030,
};

enum TypeLow : uint32_t {
    BasicTypeLow      = 0x0064,
    MotionTypeLow     = 0x0001,
    DeviceTypeLow     = 0x0002,
    NavigationTypeLow = 0x0003,
    AutoChargeTypeLow = 0x0004,
    SDKTypeLow        = 0x0005,
};

enum CommandHigh : uint32_t {
    PeriodCommandHigh = 0x00f0,
};

enum CommandLow : uint32_t {
    ReportCommandLow           = 0x0000,
    GetCommandLow              = 0x0001,
    SetCommandLow              = 0x0002,
    AddCommandLow              = 0x0003,
    DeleteCommandLow           = 0x0004,
    PeriodDistributeCommandLow = 0x0005,
};

constexpr uint32_t kBasicType   = (BaseTypeHigh << 16) | BasicTypeLow;
constexpr uint32_t kMotionType  = (BaseTypeHigh << 16) | MotionTypeLow;
constexpr uint32_t kDeviceType  = (BaseTypeHigh << 16) | DeviceTypeLow;
constexpr uint32_t kNavType     = (BaseTypeHigh << 16) | NavigationTypeLow;
constexpr uint32_t kSDKType     = (BaseTypeHigh << 16) | SDKTypeLow;

constexpr uint32_t kCmdHeartbeat = (0x0000 << 16) | PeriodDistributeCommandLow;
constexpr uint32_t kCmdSteer     = (0x0010 << 16) | SetCommandLow;
constexpr uint32_t kCmdGet       = (0x0000 << 16) | GetCommandLow;
constexpr uint32_t kCmdSet       = (0x0000 << 16) | SetCommandLow;

struct frameInfo_t {
    int frameLen{-1};
    int packetLen{-1};
    uint16_t frameId{0};
    uint8_t packetId{0};
};

struct NetInfo {
    std::string ip;
    int port;
    FromType fromType;
};

struct DataInfo : public NetInfo {
    const char* buffer;
    ssize_t len;
};
struct CmdInfo : public NetInfo {
    int type;
    int command;
};
};  // namespace types
