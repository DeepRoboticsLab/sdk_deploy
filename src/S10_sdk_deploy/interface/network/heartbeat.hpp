/**
 * @file heartbeat.hpp
 * @brief heartbeat
 * @author DeepRobotics
 * @version 1.0
 * @date 2026-01-07
 *
 * @copyright Copyright (c) 2025  DeepRobotics
 *
 */
#pragma once
#include <chrono>
#include <condition_variable>
#include <iostream>
#include <list>
#include <mutex>
#include <thread>

#include "command_types.h"

class Heartbeat {
public:
    Heartbeat() : heartbeatCheckThread_(&Heartbeat::heartbeatCheckThread, this) {}
    ~Heartbeat() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        stop_.notify_one();
        heartbeatCheckThread_.join();
    }

    void markAlive() {
        std::lock_guard<std::mutex> lock(mutex_);
        lastHeartbeatTime_ = std::chrono::steady_clock::now();
    }

    void wakeUp(const types::NetInfo& netInfo) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& clientInfo : clientInfoList_) {
            if (clientInfo.ip == netInfo.ip && clientInfo.port == netInfo.port) {
                clientInfo.isLive = true;
                return;
            }
        }

        ClientInfo clientInfo;
        clientInfo.ip = netInfo.ip;
        clientInfo.port = netInfo.port;
        clientInfo.fromType = netInfo.fromType;
        clientInfo.isLive = true;
        clientInfoList_.push_back(clientInfo);
    }

    void GetLiveList(std::list<types::NetInfo>& netInfos) {
        netInfos.clear();
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& clientInfo : clientInfoList_) {
            types::NetInfo netInfo;
            netInfo.ip = clientInfo.ip;
            netInfo.port = clientInfo.port;
            netInfo.fromType = clientInfo.fromType;
            netInfos.push_back(netInfo);
        }
    }

    void DeleteClient(const types::NetInfo& netInfo) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto it = clientInfoList_.begin(); it != clientInfoList_.end();) {
            if (it->ip == netInfo.ip && it->port == netInfo.port) {
                it = clientInfoList_.erase(it);
            } else {
                it++;
            }
        }
    }

private:
    void heartbeatCheckThread() {
        bool flag = false;
        std::unique_lock<std::mutex> lock(mutex_);
        while (!stop_.wait_for(lock, std::chrono::seconds(2), [this] { return stopping_; })) {
            auto elapsed = std::chrono::steady_clock::now() - lastHeartbeatTime_;
            if (elapsed >= std::chrono::seconds(2)) {
                if (!flag) std::cout << "Heartbeat timeout!" << std::endl;
                flag = true;
                clientInfoList_.clear();
            } else {
                flag = false;
            }

            for (auto it = clientInfoList_.begin(); it != clientInfoList_.end();) {
                if (!it->isLive) {
                    it = clientInfoList_.erase(it);
                } else {
                    it->isLive = false;
                    ++it;
                }
            }
        }
    }

    struct ClientInfo : public types::NetInfo {
        bool isLive;
    };

    std::mutex mutex_;
    std::list<ClientInfo> clientInfoList_;
    std::chrono::steady_clock::time_point lastHeartbeatTime_{};
    std::condition_variable stop_;
    bool stopping_ = false;
    std::thread heartbeatCheckThread_;
};
