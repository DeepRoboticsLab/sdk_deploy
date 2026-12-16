/**
 * @file multi_pkt_frame.hpp
 * @brief 多包帧合并处理（与 basic_server MultiPktFrame 对齐）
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
#include <cstring>
#include <memory>
#include <unistd.h>
#include <utility>
#include <vector>

#include "basic_types.h"
#include "posix_sync.hpp"

#if defined(__GNUC__) || defined(__clang__)
#define S10_MPF_NOINLINE __attribute__((noinline))
#else
#define S10_MPF_NOINLINE
#endif

class MultiPktFrame {
public:
    struct FrameBuffer {
        int frame_Id{0};
        size_t total_length{0};
        size_t received_length{0};
        // Kept sorted by packet_id for deterministic contiguous assembly
        std::vector<std::pair<int, std::vector<char>>> packets;
        bool has_header{false};
        int64_t lastTime{0};
    };

    MultiPktFrame() {
        mRunning_.store(true);
        mClearBufferThread_.StartMember<MultiPktFrame, &MultiPktFrame::clearBuffer>(this);
    }

    S10_MPF_NOINLINE ~MultiPktFrame() {
        mRunning_.store(false);
        mClearBufferThread_.Join();
        s10_sync::PosixLockGuard lock(mBufferMutex_);
        mRecvBuffers_.clear();
    }

    /**
     * @brief 处理一个分包，返回 true 表示该帧已完整
     */
    S10_MPF_NOINLINE bool dealMultiPacket(frameInfo_t& frameInfo, std::shared_ptr<char> data) {
        int recvFrameId = frameInfo.frameId;
        int recvPacketId = frameInfo.packetId;
        int64_t timestamp = s10_sync::EpochWholeSec();

        s10_sync::PosixLockGuard lock(mBufferMutex_);
        FrameBuffer* fb = findOrCreateBuffer(recvFrameId);
        fb->frame_Id = recvFrameId;
        fb->total_length = static_cast<size_t>(frameInfo.frameLen + kHeaderSize);
        fb->lastTime = timestamp;

        // 包编号有效性检查
        if (recvPacketId < 0 || recvPacketId > kMaxPacketCount) {
            std::printf("[MultiPkt] Invalid packet ID: %d\n", recvPacketId);
            return false;
        }

        // 去重并按 packetId 有序插入
        auto insert_pos = fb->packets.begin();
        while (insert_pos != fb->packets.end() && insert_pos->first < recvPacketId) {
            ++insert_pos;
        }
        if (insert_pos != fb->packets.end() && insert_pos->first == recvPacketId) {
            std::printf("[MultiPkt] Duplicate packet ID: %d\n", recvPacketId);
            return false;
        }

        // 存储数据包：packetId==0 包含完整协议头，后续包只含 body
        if (recvPacketId == 0) {
            fb->has_header = true;
            std::vector<char> packet_data(data.get(), data.get() + frameInfo.packetLen);
            fb->received_length += packet_data.size();
            fb->packets.emplace(insert_pos, recvPacketId, std::move(packet_data));
        } else {
            std::vector<char> packet_data(data.get() + kHeaderSize, data.get() + frameInfo.packetLen);
            fb->received_length += packet_data.size();
            fb->packets.emplace(insert_pos, recvPacketId, std::move(packet_data));
        }

        return checkFrameComplete(*fb);
    }

    /**
     * @brief 将已完整的帧拼接为连续 buffer
     */
    S10_MPF_NOINLINE std::shared_ptr<char> assembleAndProcessFrame(int frame_id) {
        s10_sync::PosixLockGuard lock(mBufferMutex_);
        FrameBuffer* fb = findBuffer(frame_id);
        if (!fb) {
            return nullptr;
        }
        std::shared_ptr<char> complete_buffer(
            new char[fb->total_length], [](char* p) { delete[] p; });

        size_t current_pos = 0;
        for (const auto& packet_pair : fb->packets) {
            const auto& packet_data = packet_pair.second;
            size_t packet_size = packet_data.size();

            if (current_pos + packet_size > fb->total_length) {
                std::printf("[MultiPkt] Assembly overflow!\n");
                return nullptr;
            }

            std::memcpy(complete_buffer.get() + current_pos, packet_data.data(), packet_size);
            current_pos += packet_size;
        }

        if (current_pos != fb->total_length) {
            std::printf("[MultiPkt] Length mismatch: expected=%zu actual=%zu\n",
                        fb->total_length, current_pos);
            return nullptr;
        }

        return complete_buffer;
    }

    S10_MPF_NOINLINE void clearFrameBuffer(int frame_id) {
        s10_sync::PosixLockGuard lock(mBufferMutex_);
        for (auto it = mRecvBuffers_.begin(); it != mRecvBuffers_.end(); ++it) {
            if (it->frame_Id == frame_id) {
                mRecvBuffers_.erase(it);
                return;
            }
        }
    }

private:
    FrameBuffer* findBuffer(int frame_id) {
        for (auto& fb : mRecvBuffers_) {
            if (fb.frame_Id == frame_id) return &fb;
        }
        return nullptr;
    }

    FrameBuffer* findOrCreateBuffer(int frame_id) {
        if (FrameBuffer* fb = findBuffer(frame_id)) return fb;
        mRecvBuffers_.emplace_back();
        mRecvBuffers_.back().frame_Id = frame_id;
        return &mRecvBuffers_.back();
    }

    bool checkFrameComplete(const FrameBuffer& frame_buffer) {
        if (frame_buffer.received_length < frame_buffer.total_length) return false;

        int expected_packet = 0;
        for (const auto& packet_pair : frame_buffer.packets) {
            if (packet_pair.first != expected_packet) {
                std::printf("[MultiPkt] Packet ID not contiguous, expected=%d actual=%d\n",
                            expected_packet, packet_pair.first);
                return false;
            }
            ++expected_packet;
        }

        if (!frame_buffer.has_header) {
            std::printf("[MultiPkt] Missing header packet (ID=0)\n");
            return false;
        }

        return true;
    }

    /**
     * @brief 后台线程：清理超时帧缓冲区（>3秒未更新）
     */
    S10_MPF_NOINLINE void clearBuffer() {
        while (mRunning_.load()) {
            for (int i = 0; i < 50 && mRunning_.load(); ++i) {
                usleep(20 * 1000);
            }
            if (!mRunning_.load()) break;
            int64_t timestamp = s10_sync::EpochWholeSec();

            s10_sync::PosixLockGuard lock(mBufferMutex_);
            for (auto it = mRecvBuffers_.begin(); it != mRecvBuffers_.end();) {
                if (timestamp - it->lastTime > 3) {
                    std::printf("[MultiPkt] Frame %d timeout, auto-cleared\n", it->frame_Id);
                    it = mRecvBuffers_.erase(it);
                } else {
                    ++it;
                }
            }
        }
    }

    std::atomic<bool> mRunning_{false};
    s10_sync::PosixThread mClearBufferThread_;
    std::vector<FrameBuffer> mRecvBuffers_;
    s10_sync::PosixMutex mBufferMutex_;
};
