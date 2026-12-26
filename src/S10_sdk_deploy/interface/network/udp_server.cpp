#include "udp_server.hpp"
#include "gamepad_interface.hpp"
#include "multi_pkt_frame.hpp"
#include "thread_pool.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <iostream>
#include <sys/socket.h>
#include <unistd.h>

#define UDP_PORT 30004
#define IP "0.0.0.0"
#define UDP_BUFFER_SIZE (1024 * 32)

using namespace types;

UdpServer::UdpServer(GamepadInterface* gp) : mGamepadInterface_(gp) {
    mThreadPool_ = std::make_unique<ThreadPool>(10);
    mPktFrame_ = std::make_unique<MultiPktFrame>();

    if (!Init()) {
        std::cerr << "[UdpServer] Init Failed!" << std::endl;
    }

    mIsRunning_ = true;
    mServerThread_ = std::thread(&UdpServer::RecvLoop, this);
    std::cout << "UDP Server started, listening on port: " << UDP_PORT << std::endl;
}

UdpServer::~UdpServer() {
    mIsRunning_ = false;
    if (mServerThread_.joinable()) {
        mServerThread_.join();
    }
    if (mFd >= 0) {
        std::cout << "Closing UDP socket..." << std::endl;
        close(mFd);
        mFd = -1;
    }
}

bool UdpServer::Init() {
    mFd = socket(AF_INET, SOCK_DGRAM, 0);
    if (mFd < 0) {
        perror("Create socket failed");
        return false;
    }

    int bufSize = 1024 * 1024 * 25;
    setsockopt(mFd, SOL_SOCKET, SO_RCVBUF, &bufSize, sizeof(bufSize));
    setsockopt(mFd, SOL_SOCKET, SO_SNDBUF, &bufSize, sizeof(bufSize));

    struct timeval timeout{};
    timeout.tv_sec = 5;
    timeout.tv_usec = 0;
    if (setsockopt(mFd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) < 0) {
        perror("Set timeout failed");
        close(mFd);
        return false;
    }

    int opt = 1;
    setsockopt(mFd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in serverAddr{};
    serverAddr.sin_family = AF_INET;
    serverAddr.sin_addr.s_addr = inet_addr(IP);
    serverAddr.sin_port = htons(UDP_PORT);

    if (bind(mFd, reinterpret_cast<struct sockaddr*>(&serverAddr), sizeof(serverAddr)) < 0) {
        perror("Bind failed");
        close(mFd);
        return false;
    }
    return true;
}

void UdpServer::RecvLoop() {
    struct sockaddr_in client_addr{};
    socklen_t client_addr_len = sizeof(client_addr);
    std::vector<char> buffer(UDP_BUFFER_SIZE);

    while (mIsRunning_) {
        ssize_t recvLen = recvfrom(mFd, buffer.data(), UDP_BUFFER_SIZE, 0,
                                   reinterpret_cast<struct sockaddr*>(&client_addr), &client_addr_len);
        if (recvLen > 0) {
            auto data = std::make_shared<std::vector<char>>(buffer.begin(), buffer.begin() + recvLen);
            frameInfo_t frameInfo = mGamepadInterface_->ParseHeaderInfo(data->data(), static_cast<int>(recvLen));
            if (frameInfo.frameLen <= 0) {
                continue;
            }
            if (frameInfo.frameLen + kHeaderSize == recvLen) {
                dataHandle(mFd, data, frameInfo.frameLen + kHeaderSize, client_addr);
                continue;
            }
            dealMultiPacket(mFd, frameInfo, data, client_addr);
        } else if (recvLen < 0) {
            if (errno != EAGAIN && errno != EWOULDBLOCK) {
                std::cout << "[UDP] Recv error: " << strerror(errno) << std::endl;
            }
        }
    }
}

void UdpServer::dealMultiPacket(int socket, frameInfo_t& frameInfo,
                                std::shared_ptr<std::vector<char>> data,
                                const sockaddr_in& clientAddr) {
    auto charData = std::shared_ptr<char>(new char[data->size()], [](char* p) { delete[] p; });
    std::memcpy(charData.get(), data->data(), data->size());

    if (mPktFrame_->dealMultiPacket(frameInfo, charData)) {
        auto message = mPktFrame_->assembleAndProcessFrame(frameInfo.frameId);
        if (message) {
            dataHandle(socket,
                       std::make_shared<std::vector<char>>(
                           message.get(), message.get() + frameInfo.frameLen + kHeaderSize),
                       frameInfo.frameLen + kHeaderSize, clientAddr);
        }
        mPktFrame_->clearFrameBuffer(frameInfo.frameId);
    }
}

void UdpServer::dataHandle(int socket, std::shared_ptr<std::vector<char>> data, int dataLen,
                           const sockaddr_in& clientAddr) {
    mThreadPool_->enqueue([this, socket, data, dataLen, clientAddr]() {
        FromType from_type = FromType::user;
        int data_id = -1;
        std::string res;
        DataInfo dataInfo;

        if (mGamepadInterface_->ParseHeader(data->data(), dataLen, data_id, data->data(), from_type)) {
            dataInfo.ip = inet_ntoa(clientAddr.sin_addr);
            dataInfo.port = ntohs(clientAddr.sin_port);
            dataInfo.fromType = from_type;
            dataInfo.buffer = data->data();
            dataInfo.len = dataLen - kHeaderSize;
            mGamepadInterface_->ParseData(dataInfo, res);
        } else {
            res = "Protocol header error,error code:0x2";
            if (dataLen > IDX_FROM_TYPE_BYTE) {
                uint8_t rawFromType = static_cast<uint8_t>(data->data()[IDX_FROM_TYPE_BYTE]);
                if (rawFromType == kFromTypeUser) {
                    dataInfo.fromType = FromType::user;
                }
            }
        }

        if (!res.empty()) {
            std::vector<std::string> Responses;
            mGamepadInterface_->SplitRes(res, Responses);
            size_t totalSize = res.size();
            for (int i = 0; i < static_cast<int>(Responses.size()); i++) {
                std::string Response;
                mGamepadInterface_->PackingHeaderWithData(Responses[i], Response, data_id, dataInfo, totalSize, static_cast<uint8_t>(i));
                sendData(socket, Response.c_str(), static_cast<int>(Response.length()), clientAddr);
            }
        }
    });
}

void UdpServer::sendData(int socket, const char* data, int dataLen, const sockaddr_in& clientAddr) {
    if (dataLen > 0) {
        ssize_t sentBytes = 0;
        while (sentBytes < dataLen) {
            ssize_t sendNum = sendto(socket, data + sentBytes, dataLen - sentBytes, 0,
                                     reinterpret_cast<const struct sockaddr*>(&clientAddr), sizeof(clientAddr));
            if (sendNum < 0) {
                std::cout << "Send data failure: " << strerror(errno) << std::endl;
                return;
            }
            sentBytes += sendNum;
        }
    }
}
