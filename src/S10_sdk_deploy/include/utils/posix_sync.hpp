#pragma once

#include <cstdint>
#include <cstdio>
#include <ctime>
#include <pthread.h>
#include <string>

namespace s10_sync {

class PosixMutex {
public:
    PosixMutex() { pthread_mutex_init(&m_, nullptr); }
    ~PosixMutex() { pthread_mutex_destroy(&m_); }

    PosixMutex(const PosixMutex&) = delete;
    PosixMutex& operator=(const PosixMutex&) = delete;

    void lock() { pthread_mutex_lock(&m_); }
    void unlock() { pthread_mutex_unlock(&m_); }
    pthread_mutex_t* native_handle() { return &m_; }

private:
    pthread_mutex_t m_;
};

class PosixLockGuard {
public:
    explicit PosixLockGuard(PosixMutex& m) : m_(m) { m_.lock(); }
    ~PosixLockGuard() { m_.unlock(); }

    PosixLockGuard(const PosixLockGuard&) = delete;
    PosixLockGuard& operator=(const PosixLockGuard&) = delete;

private:
    PosixMutex& m_;
};

class PosixThread {
public:
    PosixThread() = default;
    ~PosixThread() {
        if (active_) {
            pthread_join(tid_, nullptr);
            active_ = false;
        }
    }

    PosixThread(const PosixThread&) = delete;
    PosixThread& operator=(const PosixThread&) = delete;

    bool Start(void* (*fn)(void*), void* arg) {
        if (active_) return false;
        if (pthread_create(&tid_, nullptr, fn, arg) == 0) {
            active_ = true;
            return true;
        }
        return false;
    }

    template <typename Obj, void (Obj::*Method)()>
    bool StartMember(Obj* obj) {
        return Start(&MemberTrampoline<Obj, Method>, obj);
    }

    bool Joinable() const { return active_; }

    void Join() {
        if (active_) {
            pthread_join(tid_, nullptr);
            active_ = false;
        }
    }

private:
    template <typename Obj, void (Obj::*Method)()>
    static void* MemberTrampoline(void* arg) {
        (static_cast<Obj*>(arg)->*Method)();
        return nullptr;
    }

    pthread_t tid_{};
    bool active_ = false;
};

inline double MonotonicSec() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

inline double MonotonicMs() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) * 1e3 + static_cast<double>(ts.tv_nsec) * 1e-6;
}

inline int64_t MonotonicWholeSec() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec);
}

inline int64_t EpochWholeSec() {
    timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    return static_cast<int64_t>(ts.tv_sec);
}

inline std::string FormatLocalDateTimeMs() {
    timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    std::time_t sec = ts.tv_sec;
    std::tm localTime{};
    localtime_r(&sec, &localTime);
    long ms = ts.tv_nsec / 1000000L;
    char date_buf[32];
    std::strftime(date_buf, sizeof(date_buf), "%Y-%m-%d %H:%M:%S", &localTime);
    char full_buf[48];
    std::snprintf(full_buf, sizeof(full_buf), "%s.%03ld", date_buf, ms);
    return std::string(full_buf);
}

}  // namespace s10_sync
