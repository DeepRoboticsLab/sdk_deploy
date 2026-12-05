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
#include <atomic>
#include <condition_variable>
#include <list>
#include <mutex>
#include <thread>

class Heartbeat {
public:
    Heartbeat() {
        mIsRunning_ = true;
        heartbeatCheckThread_ = std::make_unique<std::thread>(&Heartbeat::heartbeatCheckThread, this);
    }
    ~Heartbeat() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            mIsRunning_ = false;
        }
        stopCondition_.notify_all();
        if (heartbeatCheckThread_ && heartbeatCheckThread_->joinable()) heartbeatCheckThread_->join();
    }

    void ReceivedPacket() {
        std::lock_guard<std::mutex> lock(mutex_);
        isConntected_ = true;
        lastHeartbeatTime_ = std::chrono::steady_clock::now();
    }

    void wakeUp(const NetInfo& netInfo) {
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

    void GetLiveList(std::list<NetInfo>& netInfos) {
        netInfos.clear();
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& clientInfo : clientInfoList_) {
            NetInfo netInfo;
            netInfo.ip = clientInfo.ip;
            netInfo.port = clientInfo.port;
            netInfo.fromType = clientInfo.fromType;
            netInfos.push_back(netInfo);
        }
    }

    void DeleteClient(const NetInfo& netInfo) {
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
        while (!stopCondition_.wait_for(lock, std::chrono::seconds(2), [this] { return !mIsRunning_; })) {
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - lastHeartbeatTime_).count();
            if (elapsed >= 2) {
                if (!flag) std::cout<<"Heartbeat timeout!"<<std::endl;
                isConntected_ = false;
                flag = true;

                clientInfoList_.clear();
            } else {
                isConntected_ = true;
                flag = false;
            }

            if (clientInfoList_.size() > 0) {
                for (auto it = clientInfoList_.begin(); it != clientInfoList_.end();) {
                    if (it->isLive == false) {
                        it = clientInfoList_.erase(it);
                    } else {
                        it->isLive = false;
                        it++;
                    }
                }
            }
        }
    }

public:
    std::atomic<bool> mIsRunning_{false};
    std::chrono::time_point<std::chrono::steady_clock> lastHeartbeatTime_;
    std::unique_ptr<std::thread> heartbeatCheckThread_;
    std::atomic<bool> isConntected_{false};

    struct ClientInfo : public NetInfo {
        bool isLive;
    };

    std::mutex mutex_;
    std::condition_variable stopCondition_;
    std::list<ClientInfo> clientInfoList_;
};
