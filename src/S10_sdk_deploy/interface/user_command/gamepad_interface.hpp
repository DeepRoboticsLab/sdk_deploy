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

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "common_types.h"
#include "user_command_interface.h"

class GamepadInterface : public interface::UserCommandInterface {
public:
    GamepadInterface(RobotName robot_name);
    ~GamepadInterface() override;

    void Start() override;
    void Stop() override;
    UserCommand* GetUserCommand() override;
    void SetMotionStateFeedback(MotionStateFeedback* msfb) override;

    /**
     * @brief 解析协议头，返回整帧长度（头+体）
     *
     * 协议头格式（16字节，与实际手柄设备对齐）:
     *   [0] 0xeb  [1] FromType(0x90/0x91)  [2] 0xeb  [3] 0x90
     *   [4-5] bodyLen(LE)  [6-7] dataId(LE)
     *   [8] dataFlag  [9-15] reserved
     */
    int ParseHeader(const char* buffer, int len);

    /**
     * @brief 解析协议头并提取帧信息（用于多包合并）
     */
    frameInfo_t ParseHeaderInfo(const char* buffer, int len);

    bool ParseHeader(const char* buffer, int len, int& data_id, char* body, FromType& fromType);

    bool ParseData(const DataInfo& dataInfo, std::string& response);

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
                               NetInfo perNetInfo = {0}, size_t totalSize = 0, uint8_t packetId = 0);

    /**
     * @brief 将大响应拆分为多个分包（每个包体最大 max_packet_size）
     */
    void SplitRes(const std::string& in, std::vector<std::string>& out,
                  size_t max_packet_size = 32 * 1024);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
