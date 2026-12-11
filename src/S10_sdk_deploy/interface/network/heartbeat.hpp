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
#include <atomic>
#include <cstdio>
#include <unistd.h>
#include <vector>
#include "basic_types.h"
#include "posix_sync.hpp"

class Heartbeat {
public:
    Heartbeat() {
        mIsRunning_.store(true);
        lastHeartbeatSec_.store(0);
        heartbeatCheckThread_.StartMember<Heartbeat, &Heartbeat::heartbeatCheckThread>(this);
    }
    ~Heartbeat() {
        mIsRunning_.store(false);
        heartbeatCheckThread_.Join();
    }

    void wakeUp(const types::NetInfo& netInfo) {
        s10_sync::PosixLockGuard lock(mutex_);
        lastHeartbeatSec_.store(s10_sync::MonotonicWholeSec());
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

    void DeleteClient(const types::NetInfo& netInfo) {
        s10_sync::PosixLockGuard lock(mutex_);
        for (auto it = clientInfoList_.begin(); it != clientInfoList_.end();) {
            if (it->ip == netInfo.ip && it->port == netInfo.port) {
                it = clientInfoList_.erase(it);
            } else {
                ++it;
            }
        }
    }

private:
    void heartbeatCheckThread() {
        bool flag = false;
        while (mIsRunning_.load()) {
            for (int i = 0; i < 20 && mIsRunning_.load(); ++i) {
                usleep(100 * 1000);
            }
            if (!mIsRunning_.load()) break;

            int64_t now_sec = s10_sync::MonotonicWholeSec();
            int64_t elapsed = now_sec - lastHeartbeatSec_.load();
            if (elapsed >= 2) {
                if (!flag) {
                    std::printf("Heartbeat timeout!\n");
                    std::fflush(stdout);
                }
                isConntected_ = false;
                flag = true;

                s10_sync::PosixLockGuard lock(mutex_);
                clientInfoList_.clear();
            } else {
                isConntected_ = true;
                flag = false;
            }

            {
                s10_sync::PosixLockGuard lock(mutex_);
                if (!clientInfoList_.empty()) {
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
        }
    }

public:
    std::atomic<bool> mIsRunning_{false};
    std::atomic<int64_t> lastHeartbeatSec_{0};
    s10_sync::PosixThread heartbeatCheckThread_;
    bool isConntected_ = false;

    struct ClientInfo : public types::NetInfo {
        bool isLive;
    };

    s10_sync::PosixMutex mutex_;
    std::vector<ClientInfo> clientInfoList_;
};
