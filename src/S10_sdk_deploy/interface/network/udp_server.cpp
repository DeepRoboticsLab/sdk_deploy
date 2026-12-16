#include "udp_server.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include "gamepad_interface.hpp"
#include "multi_pkt_frame.hpp"
#include "thread_pool.hpp"

using namespace types;

UdpServer::UdpServer(GamepadInterface* gp) : mGamepadInterface_(gp) {
    mThreadPool_ = std::make_unique<ThreadPool>(10);
    mPktFrame_ = std::make_unique<MultiPktFrame>();

    if (!Init()) {
        std::fprintf(stderr, "[UdpServer] Init Failed!\n");
    }

    mIsRunning_ = true;
    mServerThread_.StartMember<UdpServer, &UdpServer::RecvLoop>(this);
    std::printf("UDP Server started, listening on port: %d\n", UDP_PORT);
    std::fflush(stdout);
}

UdpServer::~UdpServer() {
    Stop();
}

void UdpServer::Stop() {
    mIsRunning_.store(false);
    if (mFd >= 0) {
        ::shutdown(mFd, SHUT_RDWR);
    }
    mServerThread_.Join();
    mThreadPool_.reset();
    mPktFrame_.reset();

    if (mFd >= 0) {
        std::printf("Closing UDP socket...\n");
        std::fflush(stdout);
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

    struct timeval timeout;
    timeout.tv_sec = 5;
    timeout.tv_usec = 0;
    if (setsockopt(mFd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) < 0) {
        perror("Set timeout failed");
        close(mFd);
        mFd = -1;
        return false;
    }

    int opt = 1;
    setsockopt(mFd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in serverAddr{};
    serverAddr.sin_family = AF_INET;
    serverAddr.sin_addr.s_addr = inet_addr(IP);
    serverAddr.sin_port = htons(UDP_PORT);

    if (bind(mFd, (struct sockaddr*)&serverAddr, sizeof(serverAddr)) < 0) {
        perror("Bind failed");
        close(mFd);
        mFd = -1;
        return false;
    }

    return true;
}

void UdpServer::RecvLoop() {
    struct sockaddr_in client_addr;
    socklen_t client_addr_len = sizeof(client_addr);

    std::vector<char> buffer(UDP_BUFFER_SIZE);

    while (mIsRunning_.load()) {
        if (mFd < 0) {
            usleep(20 * 1000);
            continue;
        }
        struct pollfd pfd{};
        pfd.fd = mFd;
        pfd.events = POLLIN;
        int prc = ::poll(&pfd, 1, 20);
        if (prc <= 0) {
            continue;
        }
        if (!(pfd.revents & POLLIN)) {
            if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
                break;
            }
            continue;
        }
        client_addr_len = sizeof(client_addr);
        ssize_t recvLen =
            recvfrom(mFd, buffer.data(), UDP_BUFFER_SIZE, 0, (struct sockaddr*)&client_addr, &client_addr_len);

        if (recvLen > 0) {
            auto data = std::make_shared<std::vector<char>>(buffer.begin(), buffer.begin() + recvLen);

            frameInfo_t frameInfo = mGamepadInterface_->ParseHeaderInfo(data->data(), recvLen);
            if (frameInfo.frameLen <= 0) {
                continue;
            }

            if (frameInfo.frameLen + kHeaderSize == recvLen) {
                dataHandle(mFd, data, frameInfo.frameLen + kHeaderSize, client_addr);
                continue;
            }

            dealMultiPacket(mFd, frameInfo, data, client_addr);
        } else if (recvLen < 0) {
            if (!mIsRunning_.load()) {
                break;
            }
            if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                std::printf("[UDP] Recv error: %s\n", strerror(errno));
            }
        }
    }
}

void UdpServer::dealMultiPacket(int socket, frameInfo_t& frameInfo, std::shared_ptr<std::vector<char>> data,
                                const sockaddr_in& clientAddr) {
    auto charData = std::shared_ptr<char>(new char[data->size()], [](char* p) { delete[] p; });
    memcpy(charData.get(), data->data(), data->size());

    if (mPktFrame_->dealMultiPacket(frameInfo, charData)) {
        auto message = mPktFrame_->assembleAndProcessFrame(frameInfo.frameId);
        if (message) {
            dataHandle(socket,
                       std::shared_ptr<std::vector<char>>(new std::vector<char>(
                           message.get(), message.get() + frameInfo.frameLen + kHeaderSize)),
                       frameInfo.frameLen + kHeaderSize, clientAddr);
        }
        mPktFrame_->clearFrameBuffer(frameInfo.frameId);
    }
}

void UdpServer::dataHandle(int socket, std::shared_ptr<std::vector<char>> data, int dataLen,
                           const sockaddr_in& clientAddr) {
    struct HandleTask {
        UdpServer* self;
        int socket;
        std::shared_ptr<std::vector<char>> data;
        int dataLen;
        sockaddr_in clientAddr;

        static void Run(void* raw) {
            std::unique_ptr<HandleTask> task(static_cast<HandleTask*>(raw));
            FromType from_type = FromType::inside;
            int data_id = -1;
            std::string res;
            DataInfo dataInfo;

            if (task->self->mGamepadInterface_->ParseHeader(
                    task->data->data(), task->dataLen, data_id, task->data->data(), from_type)) {
                char ip_buf[INET_ADDRSTRLEN] = {};
                inet_ntop(AF_INET, &task->clientAddr.sin_addr, ip_buf, sizeof(ip_buf));
                int port = ntohs(task->clientAddr.sin_port);

                dataInfo.ip = ip_buf;
                dataInfo.port = port;
                dataInfo.fromType = from_type;
                dataInfo.buffer = task->data->data();
                dataInfo.len = task->dataLen - kHeaderSize;

                task->self->mGamepadInterface_->ParseData(dataInfo, res);
            } else {
                res = "Protocol header error,error code:0x2";
                if (task->dataLen > IDX_FROM_TYPE_BYTE) {
                    uint8_t rawFromType = static_cast<uint8_t>(task->data->data()[IDX_FROM_TYPE_BYTE]);
                    if (rawFromType == kFromTypeUser) {
                        dataInfo.fromType = FromType::user;
                    }
                }
            }

            if (res.length() > 0) {
                std::vector<std::string> Responses;
                task->self->mGamepadInterface_->SplitRes(res, Responses);
                size_t totalSize = res.size();
                for (int i = 0; i < (int)Responses.size(); i++) {
                    std::string Response;
                    task->self->mGamepadInterface_->PackingHeaderWithData(
                        Responses[i], Response, data_id, dataInfo, totalSize, i);
                    task->self->sendData(task->socket, Response.c_str(),
                                         static_cast<int>(Response.length()), task->clientAddr);
                }
            }
        }
    };

    auto* task = new HandleTask{this, socket, std::move(data), dataLen, clientAddr};
    mThreadPool_->enqueue(&HandleTask::Run, task);
}

void UdpServer::sendData(int socket, const char* data, int dataLen, const sockaddr_in& clientAddr) {
    if (dataLen > 0) {
        ssize_t sentBytes = 0;
        while (sentBytes < dataLen) {
            ssize_t sendNum = sendto(socket, data + sentBytes, dataLen - sentBytes, 0,
                                     (struct sockaddr*)&clientAddr, sizeof(clientAddr));
            if (sendNum < 0) {
                std::printf("Send data failure: %s\n", strerror(errno));
                return;
            }
            sentBytes += sendNum;
        }
    }
}
