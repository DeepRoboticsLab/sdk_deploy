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

#include <json/json.h>

#include <algorithm>
#include <chrono>
#include <ctime>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "command_types.h"
#include "user_command_interface.h"
#include "heartbeat.hpp"

class GamepadInterface : public interface::UserCommandInterface {
public:
    explicit GamepadInterface(RobotName robot_name) : UserCommandInterface(robot_name) {
        msfb_ = nullptr;
    }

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

        int bodyLen = ((uint8_t)buffer[IDX_BODYLEN_HI] << 8) | (uint8_t)buffer[IDX_BODYLEN_LO];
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

        int bodyLen = ((uint8_t)buffer[IDX_BODYLEN_HI] << 8) | (uint8_t)buffer[IDX_BODYLEN_LO];
        int data_id = ((uint8_t)buffer[IDX_DATAID_HI] << 8) | (uint8_t)buffer[IDX_DATAID_LO];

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

        int bodyLen = ((uint8_t)buffer[IDX_BODYLEN_HI] << 8) | (uint8_t)buffer[IDX_BODYLEN_LO];
        data_id = ((uint8_t)buffer[IDX_DATAID_HI] << 8) | (uint8_t)buffer[IDX_DATAID_LO];

        if (bodyLen != len - kHeaderSize) {
            return false;
        }

        // 拷贝 body 数据
        std::memmove(body, buffer + kHeaderSize, bodyLen);
        body[bodyLen] = '\0';

        return true;
    }

    bool ParseData(const DataInfo& dataInfo, std::string& response) {
        // 每个 UDP 工作线程单独解析。仅在更新共享指令时加锁。
        CmdInfo cmd_info;
        cmd_info.ip = dataInfo.ip;
        cmd_info.port = dataInfo.port;
        cmd_info.fromType = dataInfo.fromType;
        Json::Value document;
        if (!ParseJson(dataInfo.buffer, dataInfo.len, document, cmd_info)) {
            response = "JSON format parsing failed";
            return false;
        }

        // M 系列 ProductID (0x0010) 作为 Type 高位。
        constexpr uint32_t kCA9BasicType = (CA9TypeHigh << 16) | BasicTypeLow;
        constexpr uint32_t kCA9MotionType = (CA9TypeHigh << 16) | MotionTypeLow;
        constexpr uint32_t kCA9SDKType = (CA9TypeHigh << 16) | SDKTypeLow;
        const auto& items = document["PatrolDevice"]["Items"];
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        mHeartbeat_.markAlive();

        if (cmd_info.type == kCA9BasicType && cmd_info.command == kCmdHeartbeat) {
            mHeartbeat_.wakeUp(dataInfo);
            response = buildResponse(cmd_info, 0);
        } else if (cmd_info.type == kCA9MotionType && cmd_info.command == kCmdSteer) {
            Handle_Steer(items, response, cmd_info);
        } else if (cmd_info.type == kCA9SDKType && cmd_info.command == kCmdSteer) {
            Handle_Key(items, response, cmd_info);
        } else {
            response = buildResponse(cmd_info, 1, "Unknown command");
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
                                const NetInfo& perNetInfo = {}, size_t totalSize = 0, uint8_t packetId = 0) {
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

        out[IDX_FRAME_PACKETID] = packetId;

        // 保留字节清零
        for (int i = IDX_FRAME_PACKETID + 1; i < kHeaderSize; i++) {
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
    Heartbeat mHeartbeat_;
    std::mutex cmd_mutex_;
    std::string last_ip_;
    int64_t last_time_ = 0;

    static bool ParseJson(const char* buf, int len, Json::Value& document, CmdInfo& cmd) {
        if (!buf || len <= 0) return false;

        Json::CharReaderBuilder settings;
        settings["collectComments"] = false;
        settings["allowComments"] = false;
        settings["allowTrailingCommas"] = false;
        settings["failIfExtra"] = true;
        std::unique_ptr<Json::CharReader> reader(settings.newCharReader());
        try {
            if (!reader->parse(buf, buf + len, &document, nullptr) || !document.isObject())
                return false;

            const auto& root = document["PatrolDevice"];
            if (!root.isObject() || !root.isMember("Items")) return false;

            // isInt() 也接受 5.0，协议要求 Type 和 Command 必须为整数。
            const auto integer = [](const Json::Value& value) {
                return value.type() != Json::realValue && value.isInt();
            };
            if (!integer(root["Type"]) || !integer(root["Command"])) return false;
            cmd.type = root["Type"].asInt();
            cmd.command = root["Command"].asInt();
            return true;
        } catch (const Json::Exception& e) {
            std::cerr << "JSON Parse Error: " << e.what() << std::endl;
            return false;
        }
    }

    std::string buildResponse(const CmdInfo& cmd, int errorCode, const std::string& errorMsg = "") {
        Json::Value document;
        auto& root = document["PatrolDevice"];
        root["Type"] = cmd.type;
        root["Command"] = cmd.command;
        root["Time"] = getCurrentDateTime();
        root["Items"]["ErrorCode"] = errorCode;
        if (!errorMsg.empty()) root["Items"]["ErrorMessage"] = errorMsg;

        Json::StreamWriterBuilder settings;
        settings["indentation"] = "";
        return Json::writeString(settings, document);
    }

    void Handle_Steer(const Json::Value& items, std::string& res, const CmdInfo& cmd_info) {
        if (!items.isObject() || !items.isMember("X") || !items.isMember("Y")) {
            res = buildResponse(cmd_info, 2, "Missing fields");
            return;
        }

        try {
            if (items["X"].isNumeric()) usr_cmd_->forward_vel_scale = items["X"].asFloat();
            if (items["Y"].isNumeric()) usr_cmd_->side_vel_scale = items["Y"].asFloat();
            if (items["Yaw"].isNumeric())
                usr_cmd_->turnning_vel_scale = items["Yaw"].asFloat();
        } catch (const std::exception& e) {
            res = buildResponse(cmd_info, 3, "Data type error");
            return;
        }

        std::cout << "[CMD] Steer from " << cmd_info.ip
                  << " X=" << usr_cmd_->forward_vel_scale
                  << " Y=" << usr_cmd_->side_vel_scale
                  << " Yaw=" << usr_cmd_->turnning_vel_scale << std::endl;

        auto now = std::chrono::steady_clock::now();
        auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

        if (last_ip_.empty() || last_ip_ == cmd_info.ip || timestamp - last_time_ > 2) {
            last_ip_ = cmd_info.ip;
            last_time_ = timestamp;
        } else {
            std::cout << "IP Conflict" << std::endl;
            res = buildResponse(cmd_info, 4, "IP Conflict");
            return;
        }
    }

    void Handle_Key(const Json::Value& items, std::string& res, const CmdInfo& cmd_info) {
        if (items.isObject() && items["KeyList"].isArray()) {
            std::cout << "[CMD] Key from " << cmd_info.ip << " keys=[";
            const char* delimiter = "";
            for (const auto& key : items["KeyList"]) {
                if (!key.isString()) continue;
                const auto name = key.asString();
                std::cout << delimiter << name;
                delimiter = ",";
            }
            std::cout << "]" << std::endl;

            for (const auto& key : items["KeyList"]) {
                if (!key.isString()) continue;
                const auto name = key.asString();
                if (!msfb_) continue;
                const auto state = msfb_->GetCurrentState();
                if (name == "G12_KEY_C" && (state == RobotMotionState::WaitingForStand ||
                                            state == RobotMotionState::LieDown)) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                    std::cout << "[MODE] Standing Up\n";
                } else if (name == "G12_KEY_A" && state == RobotMotionState::StandingUp) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                    std::cout << "[MODE] RL Control\n";
                } else if (name == "G12_KEY_B" && (state == RobotMotionState::StandingUp ||
                                                   state == RobotMotionState::RLControlMode)) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                    std::cout << "[MODE] Lie Down\n";
                } else if (name == "G12_KEY_D") {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                    std::cout << "[MODE] Joint Damping\n";
                }
            }
        }
        res = buildResponse(cmd_info, 0);
    }

    std::string getCurrentDateTime() {
        auto now = std::chrono::system_clock::now();
        std::time_t currentTime = std::chrono::system_clock::to_time_t(now);
        std::tm localTime{};
        localtime_r(&currentTime, &localTime);
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
        std::stringstream ss;
        ss << std::put_time(&localTime, "%Y-%m-%d %H:%M:%S") << "." << std::setw(3) << std::setfill('0') << ms.count();
        return ss.str();
    }
};
