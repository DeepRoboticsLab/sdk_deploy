// GamepadInterface JSON codec (isolated TU compiling real include/utils/json.hpp / nlohmann::json)
#define JSON_NO_IO 1
#define JSON_USE_IMPLICIT_CONVERSIONS 0
#define JSON_DISABLE_ENUM_SERIALIZATION 1
#define JSON_USE_GLOBAL_UDLS 0

#include "gamepad_interface.hpp"
#include "json.hpp"

#include <chrono>
#include <cstdio>
#include <ctime>
#include <iostream>
#include <stdexcept>
#include <string>

using json = nlohmann::json;

namespace {

constexpr uint32_t kCA9BasicType  = (CA9TypeHigh << 16) | BasicTypeLow;
constexpr uint32_t kCA9MotionType = (CA9TypeHigh << 16) | MotionTypeLow;
constexpr uint32_t kCA9SDKType    = (CA9TypeHigh << 16) | SDKTypeLow;

std::string getCurrentDateTime() {
    auto now = std::chrono::system_clock::now();
    std::time_t currentTime = std::chrono::system_clock::to_time_t(now);
    std::tm* localTime = std::localtime(&currentTime);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
    char buf[32];
    std::snprintf(
        buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d.%03lld",
        localTime->tm_year + 1900, localTime->tm_mon + 1, localTime->tm_mday,
        localTime->tm_hour, localTime->tm_min, localTime->tm_sec,
        static_cast<long long>(ms.count()));
    return std::string(buf);
}

bool ParseJsonPayload(const char* buf, int len, json& document, int& type, int& command, json& items) {
    if (!buf || len == 0) return false;

    try {
        document = json::parse(buf, buf + len);

        if (!document.is_object() || !document.contains("PatrolDevice"))
            throw std::runtime_error("No PatrolDevice");

        json& root = document["PatrolDevice"];
        if (!root.is_object()) throw std::runtime_error("PatrolDevice not object");

        if (!root.contains("Items")) throw std::runtime_error("No Items");

        items = root["Items"];

        if (!root.contains("Type") || !root.contains("Command"))
            throw std::runtime_error("No Type/Command");

        if (!root["Type"].is_number_integer() || !root["Command"].is_number_integer())
            throw std::runtime_error("Type/Command not Int");

        type = root["Type"].get<int>();
        command = root["Command"].get<int>();

    } catch (const json::parse_error& e) {
        std::cerr << "JSON Parse Error: " << e.what() << std::endl;
        return false;
    } catch (const std::exception& e) {
        std::cerr << "JSON Logic Error: " << e.what() << std::endl;
        return false;
    }
    return true;
}

std::string BuildJsonResponse(const CmdInfo& cmd_info, int errorCode, const std::string& errorMsg = "") {
    json document = json::object();
    json& root = document["PatrolDevice"];
    root = json::object();
    root["Type"] = cmd_info.type;
    root["Command"] = cmd_info.command;
    root["Time"] = getCurrentDateTime();

    json& items = root["Items"];
    items = json::object();
    items["ErrorCode"] = errorCode;
    if (!errorMsg.empty()) {
        items["ErrorMessage"] = errorMsg;
    }
    return document.dump();
}

}  // namespace

bool GamepadInterface::ParseData(const DataInfo& dataInfo, std::string& response) {
    int type = 0, command = 0;

    TouchHeartbeat();

    json document;
    json items;
    if (!ParseJsonPayload(dataInfo.buffer, static_cast<int>(dataInfo.len), document, type, command, items)) {
        response = "JSON format parsing failed";
        return false;
    }

    CmdInfo cmd_info;
    cmd_info.ip = dataInfo.ip;
    cmd_info.port = dataInfo.port;
    cmd_info.fromType = dataInfo.fromType;
    cmd_info.type = type;
    cmd_info.command = command;

    if (static_cast<uint32_t>(type) == kCA9BasicType && static_cast<uint32_t>(command) == kCmdHeartbeat) {
        NetInfo netInfo;
        netInfo.ip = cmd_info.ip;
        netInfo.port = cmd_info.port;
        netInfo.fromType = cmd_info.fromType;
        WakeupHeartbeat(netInfo);
        response = BuildJsonResponse(cmd_info, 0);
        return true;
    }

    if (static_cast<uint32_t>(type) == kCA9MotionType && static_cast<uint32_t>(command) == kCmdSteer) {
        if (!items.contains("X") || !items.contains("Y")) {
            response = BuildJsonResponse(cmd_info, 2, "Missing fields");
            return true;
        }
        try {
            if (items["X"].is_number()) usr_cmd_->forward_vel_scale = items["X"].get<float>();
            if (items["Y"].is_number()) usr_cmd_->side_vel_scale = items["Y"].get<float>();
            if (items.contains("Yaw") && items["Yaw"].is_number())
                usr_cmd_->turnning_vel_scale = items["Yaw"].get<float>();
        } catch (const std::exception&) {
            response = BuildJsonResponse(cmd_info, 3, "Data type error");
            return true;
        }

        std::cout << "[CMD] Steer from " << cmd_info.ip
                  << " X=" << usr_cmd_->forward_vel_scale
                  << " Y=" << usr_cmd_->side_vel_scale
                  << " Yaw=" << usr_cmd_->turnning_vel_scale << std::endl;

        if (!CheckSteerIpConflict(cmd_info.ip)) {
            std::cout << "IP Conflict" << std::endl;
            response = BuildJsonResponse(cmd_info, 4, "IP Conflict");
        }
        return true;
    }

    if (static_cast<uint32_t>(type) == kCA9SDKType && static_cast<uint32_t>(command) == kCmdSteer) {
        if (items.contains("KeyList") && items["KeyList"].is_array()) {
            std::cout << "[CMD] Key from " << cmd_info.ip << " keys=[";
            for (size_t i = 0; i < items["KeyList"].size(); i++) {
                if (i > 0) std::cout << ",";
                std::cout << items["KeyList"][i].get<std::string>();
            }
            std::cout << "]" << std::endl;

            for (const auto& key : items["KeyList"]) {
                if (key.is_string()) {
                    ApplyKeyCommand(key.get<std::string>());
                }
            }
        }
        response = BuildJsonResponse(cmd_info, 0);
        return true;
    }

    response = BuildJsonResponse(cmd_info, 1, "Unknown command");
    return true;
}
