/**
 * @file gamepad_interface.hpp
 * @brief gamepad
 * @author DeepRobotics
 * @version 1.0
 * @date 2026-01-07
 *
 * @copyright Copyright (c) 2025  DeepRobotics
 *
 */

#pragma once

#include <arpa/inet.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "command_types.h"
#include "custom_types.h"
#include "heartbeat.hpp"
#include "gamepad_packet.hpp"
#include "user_command_base.h"

using json = nlohmann::json;

class GamepadInterface : public UserCommandInterface {
public:
    GamepadInterface(RobotName robot_name) : UserCommandInterface(robot_name) {
        mHeartbeat_ = std::make_unique<Heartbeat>();
    }

    ~GamepadInterface() {}

    void Start() override {
        std::cout << "\n╔════════════════════════════════════════════════╗\n"
                  << "║                GAMEPAD TELEOP                  ║\n"
                  << "╚════════════════════════════════════════════════╝\n"
                  << "  Movement:  Left joystick\n"
                  << "  Rotation:  Right joystick\n"
                  << "  Mode:      R2 (damping)  L1 (stand)  L2 (control)\n"
                  << "\n";
    }

    void Stop() override {}
    UserCommand* GetUserCommand() override { return usr_cmd_; }
    /**
     * @brief 解析协议头，返回整帧长度（头+体）
     *
     * 协议头格式（16字节，与实际手柄设备对齐）:
     *   [0] 0xeb  [1] FromType(0x90/0x91)  [2] 0xeb  [3] 0x90
     *   [4-5] bodyLen(LE)  [6-7] dataId(LE)
     *   [8] dataFlag  [9-15] reserved
     */
    int ParseHeader(const char* buffer, int len) {
        if (len < kHeaderSize) return -1;

        // 检查魔数: [0]=0xeb, [2]=0xeb, [3]=0x90
        if ((uint8_t)buffer[IDX_MAGIC0] != kMagicByte0 ||
            (uint8_t)buffer[IDX_MAGIC1] != kMagicByte2 ||
            (uint8_t)buffer[IDX_MAGIC2] != kMagicByte3) {
            return -1;
        }

        // 检查 FromType 字节
        if ((uint8_t)buffer[IDX_FROM_TYPE_BYTE] != kFromTypeInside &&
            (uint8_t)buffer[IDX_FROM_TYPE_BYTE] != kFromTypeUser) {
            return -1;
        }

        int bodyLen = ((uint16_t)buffer[IDX_BODYLEN_HI] << 8) | (uint8_t)buffer[IDX_BODYLEN_LO];
        return bodyLen + kHeaderSize;
    }

    /**
     * @brief 解析协议头并提取帧信息（用于多包合并）
     */
    frameInfo_t ParseHeaderInfo(const char* buffer, int len) {
        frameInfo_t info;
        if (len < kHeaderSize) {
            info.frameLen = -1;
            return info;
        }

        if ((uint8_t)buffer[IDX_MAGIC0] != kMagicByte0 ||
            (uint8_t)buffer[IDX_MAGIC1] != kMagicByte2 ||
            (uint8_t)buffer[IDX_MAGIC2] != kMagicByte3) {
            info.frameLen = -1;
            return info;
        }

        if ((uint8_t)buffer[IDX_FROM_TYPE_BYTE] != kFromTypeInside &&
            (uint8_t)buffer[IDX_FROM_TYPE_BYTE] != kFromTypeUser) {
            info.frameLen = -1;
            return info;
        }

        int bodyLen = ((uint16_t)buffer[IDX_BODYLEN_HI] << 8) | (uint8_t)buffer[IDX_BODYLEN_LO];
        int data_id = ((uint16_t)buffer[IDX_DATAID_HI] << 8) | (uint8_t)buffer[IDX_DATAID_LO];

        info.frameLen = bodyLen;
        info.frameId = static_cast<uint16_t>(data_id);
        info.packetLen = len;
        info.packetId = static_cast<uint8_t>(buffer[IDX_FRAME_PACKETID]);
        return info;
    }

    bool ParseHeader(const char* buffer, int len, int& data_id, char* body, FromType& fromType) {
        if (len < kHeaderSize) return false;

        // 检查魔数: [0]=0xeb, [2]=0xeb, [3]=0x90
        if ((uint8_t)buffer[IDX_MAGIC0] != kMagicByte0 ||
            (uint8_t)buffer[IDX_MAGIC1] != kMagicByte2 ||
            (uint8_t)buffer[IDX_MAGIC2] != kMagicByte3) {
            return false;
        }

        // 解析 FromType
        if ((uint8_t)buffer[IDX_FROM_TYPE_BYTE] == kFromTypeInside) {
            fromType = FromType::inside;
        } else if ((uint8_t)buffer[IDX_FROM_TYPE_BYTE] == kFromTypeUser) {
            fromType = FromType::user;
        } else {
            return false;
        }

        int bodyLen = ((uint16_t)buffer[IDX_BODYLEN_HI] << 8) | (uint8_t)buffer[IDX_BODYLEN_LO];
        data_id = ((uint16_t)buffer[IDX_DATAID_HI] << 8) | (uint8_t)buffer[IDX_DATAID_LO];

        if (bodyLen != len - kHeaderSize) {
            return false;
        }

        // 拷贝 body 数据
        // The UDP receiver also unpacks in place.
        std::memmove(body, buffer + kHeaderSize, bodyLen);
        body[bodyLen] = '\0';

        return true;
    }

    bool ParseData(const DataInfo& dataInfo, std::string& response) {
        int type = 0, command = 0;

        mHeartbeat_->isConntected_ = true;
        mHeartbeat_->lastHeartbeatTime_ = std::chrono::steady_clock::now();

        GamepadPacket document;
        if (!ParseJson(dataInfo.buffer, dataInfo.len, document, type, command)) {
            response = "JSON format parsing failed";
            return false;
        }

        const auto& items = document.device.items;
        CmdInfo cmd_info;
        cmd_info.ip = dataInfo.ip;
        cmd_info.port = dataInfo.port;
        cmd_info.fromType = dataInfo.fromType;
        cmd_info.type = type;
        cmd_info.command = command;

        // 实际手柄设备使用 M 系列 ProductID (0x0010) 作为 Type 高位，直接分派三种固定指令。
        constexpr uint32_t ca9 = CA9TypeHigh << 16;
        if (type == (ca9 | BasicTypeLow) && command == kCmdHeartbeat) {
            Handle_Heartbeat(response, cmd_info);
        } else if (type == (ca9 | MotionTypeLow) && command == kCmdSteer) {
            Handle_Steer(items, response, cmd_info);
        } else if (type == (ca9 | SDKTypeLow) && command == kCmdSteer) {
            Handle_Key(items, response, cmd_info);
        } else {
            // std::cout << "[CMD] Unknown command from " << cmd_info.ip
            //           << " Type=" << type << " Command=" << command << std::endl;
            response = buildResponse(cmd_info, Reply::UnknownCommand);
        }
        return true;
    }

    /**
     * @brief 打包协议头（与实际手柄设备协议对齐）
     *
     * @param in         响应 body 数据
     * @param out        输出：头 + body
     * @param data_id    数据ID
     * @param perNetInfo 对端网络信息
     * @param totalSize  分包场景下原始总大小（0 表示不分包）
     * @param packetId   分包序号
     */
    void PackingHeaderWithData(const std::string& in, std::string& out, int data_id = 0,
                                NetInfo perNetInfo = {0}, size_t totalSize = 0, uint8_t packetId = 0) {
        out.resize(kHeaderSize);

        // 魔数: [0]=0xeb, [2]=0xeb, [3]=0x90
        out[IDX_MAGIC0] = kMagicByte0;
        out[IDX_MAGIC1] = kMagicByte2;  // 0xeb
        out[IDX_MAGIC2] = kMagicByte3;  // 0x90

        // FromType: [1]=0x90/0x91
        if (perNetInfo.fromType == FromType::inside) {
            out[IDX_FROM_TYPE_BYTE] = kFromTypeInside;
        } else {
            out[IDX_FROM_TYPE_BYTE] = kFromTypeUser;
        }

        // body 长度（分包场景使用 totalSize）
        size_t size = (totalSize > 0) ? totalSize : in.size();
        out[IDX_BODYLEN_LO] = (uint8_t)(size & 0xFF);
        out[IDX_BODYLEN_HI] = (uint8_t)((size >> 8) & 0xFF);

        // data_id
        out[IDX_DATAID_LO] = (uint8_t)(data_id & 0xFF);
        out[IDX_DATAID_HI] = (uint8_t)((data_id >> 8) & 0xFF);

        // 数据类型：JSON
        out[IDX_DATATYPE] = 0x01;

        // 保留字节清零
        for (int i = IDX_FRAME_PACKETID; i < kHeaderSize; i++) {
            out[i] = 0x00;
        }

        out += in;
    }

    /**
     * @brief 将大响应拆分为多个分包（每个包体最大 max_packet_size）
     */
    void SplitRes(const std::string& in, std::vector<std::string>& out, size_t max_packet_size = 32 * 1024) {
        out.clear();
        if (in.size() <= max_packet_size) {
            out.push_back(in);
            return;
        }
        size_t offset = 0;
        while (offset < in.size()) {
            size_t chunkLen = std::min(max_packet_size, in.size() - offset);
            out.push_back(in.substr(offset, chunkLen));
            offset += chunkLen;
        }
    }

private:
    std::unique_ptr<Heartbeat> mHeartbeat_;

    bool ParseJson(const char* buf, int len, GamepadPacket& document, int& type, int& command) {
        if (!buf || len <= 0) return false;

        try {
            if (!document.read(buf, buf + len)) return false;
            const auto& root = document.device;
            if (root.kind == json::value_t::discarded) throw std::runtime_error("No PatrolDevice");
            if (root.kind != json::value_t::object) throw std::runtime_error("PatrolDevice not object");
            if (!root.items.present) throw std::runtime_error("No Items");
            if (!root.type.present() || !root.command.present()) throw std::runtime_error("No Type/Command");
            if (!root.type.integer() || !root.command.integer()) throw std::runtime_error("Type/Command not Int");

            type = root.type.get<int>();
            command = root.command.get<int>();
        } catch (const json::parse_error& e) {
            std::cerr << "JSON Parse Error: " << e.what() << std::endl;
            return false;
        } catch (const std::exception& e) {
            std::cerr << "JSON Logic Error: " << e.what() << std::endl;
            return false;
        }
        return true;
    }

    enum class Reply { Ok, UnknownCommand, MissingFields, DataTypeError, IpConflict };

    // Only these fixed ASCII fragments enter the wire format. Keep the same
    // key order and compact representation as the original json::dump().
    static const char* replyItems(Reply reply) {
        switch (reply) {
            case Reply::Ok:             return R"({"ErrorCode":0})";
            case Reply::UnknownCommand: return R"({"ErrorCode":1,"ErrorMessage":"Unknown command"})";
            case Reply::MissingFields:  return R"({"ErrorCode":2,"ErrorMessage":"Missing fields"})";
            case Reply::DataTypeError:  return R"({"ErrorCode":3,"ErrorMessage":"Data type error"})";
            case Reply::IpConflict:     return R"({"ErrorCode":4,"ErrorMessage":"IP Conflict"})";
        }
        throw std::logic_error("Unhandled gamepad reply");
    }

    static std::string buildResponse(const CmdInfo& cmd_info, Reply reply) {
        const auto now = std::chrono::system_clock::now();
        const auto seconds = std::chrono::system_clock::to_time_t(now);
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
        std::tm local{};
        if (!localtime_r(&seconds, &local)) throw std::runtime_error("Invalid gamepad timestamp");

        // One formatting pass for the integers and local time. No request
        // strings enter the response, and no generic JSON writer is needed.
        char buffer[192];
        const int count = std::snprintf(buffer, sizeof(buffer),
            R"({"PatrolDevice":{"Command":%d,"Items":%s,"Time":"%04d-%02d-%02d %02d:%02d:%02d.%03d","Type":%d}})",
            cmd_info.command, replyItems(reply), local.tm_year + 1900, local.tm_mon + 1, local.tm_mday,
            local.tm_hour, local.tm_min, local.tm_sec, static_cast<int>(ms.count()), cmd_info.type);
        if (count < 0 || static_cast<size_t>(count) >= sizeof(buffer))
            throw std::runtime_error("Invalid gamepad reply length");
        return std::string(buffer, static_cast<size_t>(count));
    }

    void Handle_Heartbeat(std::string& res, const CmdInfo& cmd_info) {
        NetInfo netInfo;
        netInfo.ip = cmd_info.ip;
        netInfo.port = cmd_info.port;
        netInfo.fromType = cmd_info.fromType;
        mHeartbeat_->wakeUp(netInfo);

        // std::cout << "[CMD] Heartbeat from " << cmd_info.ip << ":" << cmd_info.port << std::endl;
        res = buildResponse(cmd_info, Reply::Ok);
    }

    void Handle_Steer(const GamepadPacket::Items& items, std::string& res, const CmdInfo& cmd_info) {
        if (!items.x.present() || !items.y.present()) {
            res = buildResponse(cmd_info, Reply::MissingFields);
            return;
        }

        try {
            if (items.x.number()) usr_cmd_->forward_vel_scale = items.x.get<float>();
            if (items.y.number()) usr_cmd_->side_vel_scale = items.y.get<float>();
            if (items.yaw.number())
                usr_cmd_->turnning_vel_scale = items.yaw.get<float>();
        } catch (const std::exception& e) {
            res = buildResponse(cmd_info, Reply::DataTypeError);
            return;
        }

        std::cout << "[CMD] Steer from " << cmd_info.ip
                  << " X=" << usr_cmd_->forward_vel_scale
                  << " Y=" << usr_cmd_->side_vel_scale
                  << " Yaw=" << usr_cmd_->turnning_vel_scale << std::endl;

        static std::string LastPerIp = "";
        static int64_t LastPerTime = 0;
        auto now = std::chrono::steady_clock::now();
        auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

        if (LastPerIp == "" || LastPerIp == cmd_info.ip) {
            LastPerIp = cmd_info.ip;
            LastPerTime = timestamp;
        } else if (timestamp - LastPerTime > 2) {
            LastPerIp = cmd_info.ip;
            LastPerTime = timestamp;
        } else {
            std::cout << "IP Conflict" << std::endl;
            res = buildResponse(cmd_info, Reply::IpConflict);
            return;
        }
    }

    static KeyCode GetKeyCode(const std::string& key) {
        if (key == "G12_KEY_C") return KeyCode::L1;
        if (key == "G12_KEY_A") return KeyCode::L2;
        if (key == "G12_KEY_B") return KeyCode::R1;
        if (key == "G12_KEY_D") return KeyCode::R2;
        return KeyCode::UNKNOWN;
    }

    void Handle_Key(const GamepadPacket::Items& items, std::string& res, const CmdInfo& cmd_info) {
        const auto& keys = items.keys;
        if (keys.array) {
            std::cout << "[CMD] Key from " << cmd_info.ip << " keys=[";
            for (size_t i = 0; i < keys.names.size(); ++i) {
                if (i > 0) std::cout << ",";
                std::cout << keys.names[i];
            }
            if (keys.bad_type) {
                if (!keys.names.empty()) std::cout << ",";
                throw json::type_error::create(302, std::string("type must be string, but is ") + keys.bad_type, nullptr);
            }
            std::cout << "]" << std::endl;

            for (const auto& key : keys.names) {
                switch (GetKeyCode(key)) {
                    case KeyCode::L1:
                        if (interface::ReadMotionState(msfb_) == RobotMotionState::WaitingForStand
                            || interface::ReadMotionState(msfb_) == RobotMotionState::LieDown) {
                            usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                            std::cout << "[MODE] Standing Up\n";
                        }
                        break;
                    case KeyCode::L2:
                        if (interface::ReadMotionState(msfb_) == RobotMotionState::StandingUp) {
                            usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                            std::cout << "[MODE] RL Control\n";
                        }
                        break;
                    case KeyCode::R1:
                        if (interface::ReadMotionState(msfb_) == RobotMotionState::StandingUp
                            || interface::ReadMotionState(msfb_) == RobotMotionState::RLControlMode) {
                            usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                            std::cout << "[MODE] Lie Down\n";
                        }
                        break;
                    case KeyCode::R2:
                        usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                        std::cout << "[MODE] Joint Damping\n";
                        break;
                    default:
                        break;
                }
            }
        }
        res = buildResponse(cmd_info, Reply::Ok);
    }
};
